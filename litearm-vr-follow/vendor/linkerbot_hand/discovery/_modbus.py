"""Read-only, bounded register-profile recognition on an RTU bus."""

from __future__ import annotations

from functools import partial
from typing import cast

from linkerbot_transport import MessageTransport, SendOutcome
from linkerbot_transport import TimeoutError as TransportTimeout
from linkerbot_transport.modbus import (
    ModbusExceptionError,
    ModbusRequest,
    ModbusResponse,
    ModbusRouteKey,
)

from ..api.enums import HandSide, TransportKind
from ..api.errors import IdentityMismatchError, ProtocolError
from ..capabilities.registry import get_declared_capabilities
from ..protocols.base import IdentityResult
from ..protocols.l6.modbus import L6_IDENTITY
from ..protocols.l20.identity import L20_FACTORY_MODELS
from ..protocols.l20.modbus import L20ModbusBackend
from ..protocols.modbus.identity import numeric_identity, product_identity
from ..protocols.o6.modbus import O6_IDENTITY
from . import _budget
from .contracts import (
    DiscoveryAddress,
    DiscoveryCandidate,
    DiscoveryChannel,
    DiscoveryConfig,
    DiscoveryFailure,
    DiscoveryIdentity,
    DiscoveryProblem,
    DiscoverySource,
    DiscoveryStatus,
)


def _read(
    transport: object, slave: int, address: int, count: int, config: DiscoveryConfig
) -> tuple[int, ...]:
    request = ModbusRequest(
        slave,
        4,
        address,
        count,
        response_timeout_s=_budget.remaining(config.response_timeout_s),
    )
    binding = cast(MessageTransport[object], transport)
    subscription = binding.subscribe_routes(
        (request.route_key,), queue_capacity=config.route_queue_capacity
    )
    try:
        overflow = subscription.get_health().overflows
        receipt = binding.send(request)
        result = receipt.result(timeout=_budget.remaining(config.send_timeout_s))
        if result.outcome is not SendOutcome.DISPATCHED:
            raise ProtocolError(
                f"Modbus discovery send completed as {result.outcome.value}"
            )
        deadline = _budget.time.monotonic() + _budget.remaining(
            config.response_timeout_s
        )
        while True:
            wait = deadline - _budget.time.monotonic()
            if wait <= 0:
                raise TransportTimeout("Modbus identity response timed out")
            routed = subscription.receive(timeout_s=wait)
            if subscription.get_health().overflows != overflow:
                raise ProtocolError("Modbus discovery receive queue overflowed")
            message = routed.message
            # RTU has no transaction token on wire. The transport owns bus
            # exclusion, CRC, request association and timeout quarantine.
            if (
                not isinstance(message, ModbusResponse)
                or message.request is not request
            ):
                continue
            message.raise_for_exception()
            if len(message.registers) != count:
                raise ProtocolError(
                    "Modbus identity response has invalid register count"
                )
            return message.registers
    finally:
        subscription.close()


def probe_modbus(
    source: DiscoverySource,
    channel: DiscoveryChannel,
    config: DiscoveryConfig,
    candidates: list[DiscoveryCandidate],
    failures: list[DiscoveryFailure],
) -> bool:
    # Reuse discovery cleanup/recipe/report handling without coupling the
    # generic CAN identity runner to Modbus framing.
    from ._engine import (
        _close_transport,
        _open_transport,
        _record_failure,
        _transport_spec,
        _verified_candidate,
    )

    transport: object | None = None
    failed = False
    try:
        transport = source.create_transport(channel, TransportKind.RS485)
        _open_transport(transport)
        recipe = _transport_spec(source, channel, TransportKind.RS485)
        for slave in config.rs485.slave_ids:
            if _budget.expired():
                break
            results: list[IdentityResult] = []
            problems: list[DiscoveryProblem] = []
            for model, start, count in (
                ("O6", 30, 15),
                ("L6", 154, 10),
                ("L20", 200, 23),
            ):
                if _budget.expired():
                    break
                try:
                    registers = _read(transport, slave, start, count, config)
                except (TransportTimeout, ModbusExceptionError):
                    continue
                result = _recognize(model, slave, registers)
                if result is not None:
                    results.append(result)
            if _budget.expired():
                # No model is accepted until every competing profile was checked.
                break
            address = DiscoveryAddress("modbus_rtu", slave, slave, False, node_id=slave)
            if len(results) == 1:
                candidates.append(
                    _verified_candidate(
                        channel,
                        TransportKind.RS485,
                        address,
                        recipe,
                        results[0],
                        reported_side=results[0].device_info.side,
                    )
                )
            elif len(results) > 1:
                problems.append(
                    DiscoveryProblem(
                        "ambiguous_modbus_profile",
                        "endpoint matches multiple Modbus identity layouts: "
                        + ", ".join(r.device_info.model for r in results),
                    )
                )
                candidates.append(
                    DiscoveryCandidate(
                        channel=channel,
                        wire_protocol=TransportKind.RS485,
                        address=address,
                        status=DiscoveryStatus.PARTIAL,
                        identity=DiscoveryIdentity(None, None),
                        transport=recipe,
                        problems=tuple(problems),
                    )
                )
    except Exception as error:  # noqa: BLE001 - independent serial adapter boundary
        failed = True
        _record_failure(
            failures,
            operation="probe_modbus_identity",
            error=error,
            channel=channel,
            wire_protocol=TransportKind.RS485,
        )
    finally:
        if transport is not None:
            try:
                _close_transport(transport)
            except Exception as error:  # noqa: BLE001 - retain failed-close cleanup
                failed = True
                _record_failure(
                    failures,
                    operation="close_modbus_probe_transport",
                    error=error,
                    channel=channel,
                    wire_protocol=TransportKind.RS485,
                    cleanup=partial(_close_transport, transport),
                )
    return failed


def _recognize(
    model: str, slave: int, registers: tuple[int, ...]
) -> IdentityResult | None:
    if model in ("L6", "O6"):
        # The agreed provisional rule is location + ASCII L/R, reinforced by
        # DOF and the complete identity block. A generic nonzero reply is not ID.
        if registers[0] != 6 or registers[5] not in (ord("L"), ord("R")):
            return None
        side = HandSide.LEFT if registers[5] == ord("L") else HandSide.RIGHT
        return numeric_identity(
            registers,
            capabilities=get_declared_capabilities(
                model, side=side, protocol="modbus_rtu"
            ),
            layout=L6_IDENTITY if model == "L6" else O6_IDENTITY,
            endpoint_id=ModbusRouteKey(slave),
        )
    for side in (HandSide.LEFT, HandSide.RIGHT):
        try:
            product = product_identity(
                registers[12:23], factory_models=L20_FACTORY_MODELS, side=side
            )
        except IdentityMismatchError:
            continue
        if product is not None:
            return L20ModbusBackend(slave_id=slave).identity_from_registers(
                registers,
                get_declared_capabilities("L20", side=side, protocol="modbus_rtu"),
            )
    return None
