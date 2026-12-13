"""Mock PLC: a pymodbus TCP server with the same register map as the Codesys program.

Run:  uv run python -m mock_plc.server --port 5020
"""

from __future__ import annotations

import argparse
import asyncio
import logging
import time

from pymodbus.server import ModbusTcpServer
from pymodbus.simulator import DataType, SimData, SimDevice

from .io_map import DEFAULT_PORT, HR_COUNT, IR_COUNT, SCAN_TIME, UNIT_ID, PackML
from .logic import LineController

log = logging.getLogger("mock_plc")

FC_READ_HOLDING = 3
FC_READ_INPUT = 4


def build_device() -> SimDevice:
    """Separate blocks per table, sized exactly to the map.

    Anything outside HR0-4 / IR0-11 returns ILLEGAL DATA ADDRESS, as a Codesys
    slave sized to 5 holding and 12 input registers would. Coils and discrete
    inputs are not part of the map. pymodbus needs a bit block, so a single
    placeholder sits at address 65535, leaving address 0 upward undefined
    (reads return ILLEGAL DATA ADDRESS).
    """
    no_bits = [SimData(65535, values=False, datatype=DataType.BITS, readonly=True)]
    return SimDevice(
        id=UNIT_ID,
        simdata=(
            no_bits,  # coils
            no_bits,  # discrete inputs
            [SimData(0, values=[0] * HR_COUNT, datatype=DataType.REGISTERS)],
            [SimData(0, values=[0] * IR_COUNT, datatype=DataType.REGISTERS)],
        ),
    )


class MockPlc:
    def __init__(self, host: str = "127.0.0.1", port: int = DEFAULT_PORT, scan_time: float = SCAN_TIME):
        self.host, self.port, self.scan_time = host, port, scan_time
        self.controller = LineController()
        self._server: ModbusTcpServer | None = None
        self._tasks: list[asyncio.Task] = []

    async def scan_once(self, now: float | None = None) -> list[int]:
        assert self._server is not None, "start() first"
        runtime = self._server.context.devices[UNIT_ID]
        hr = await runtime.async_getValues(FC_READ_HOLDING, 0, HR_COUNT)
        ir = self.controller.scan(list(hr), time.monotonic() if now is None else now)
        await runtime.async_setValues(FC_READ_INPUT, 0, ir)
        return ir

    async def _scan_loop(self) -> None:
        last_state: PackML | None = None
        last_fault = 0
        last_dbg = None
        while True:
            await self.scan_once()
            c = self.controller
            if log.isEnabledFor(logging.DEBUG):
                dbg = (c.pusher1.extending, c.pusher2.extending, c._pending_recirc, c._lane2_transit, c._merging)
                if dbg != last_dbg:
                    log.debug("pusher1=%s pusher2=%s pending_recirc=%s lane2_transit=%s merging=%s", *dbg)
                    last_dbg = dbg
            if c.state != last_state or c.first_fault != last_fault:
                log.info("state=%s first_fault=%s faults=%s", c.state.name, c.first_fault,
                         sorted(int(f) for f in c.latched))
                last_state, last_fault = c.state, c.first_fault
            await asyncio.sleep(self.scan_time)

    async def start(self) -> None:
        self._server = ModbusTcpServer(build_device(), address=(self.host, self.port))
        await self._server.serve_forever(background=True)
        self._tasks = [asyncio.create_task(self._scan_loop())]
        log.info("mock PLC listening on %s:%s (unit %s)", self.host, self.port, UNIT_ID)

    async def stop(self) -> None:
        if self._server is not None:
            await self._server.shutdown()
        for task in self._tasks:
            task.cancel()
        await asyncio.gather(*self._tasks, return_exceptions=True)


async def _main(host: str, port: int) -> None:
    plc = MockPlc(host, port)
    await plc.start()
    try:
        await asyncio.Event().wait()
    finally:
        await plc.stop()


def main() -> None:
    parser = argparse.ArgumentParser(description="Mock PLC (Modbus TCP server)")
    parser.add_argument("--host", default="127.0.0.1", help="bind address (default 127.0.0.1; Windows reaches it via WSL localhost forwarding)")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("-v", "--verbose", action="store_true")
    args = parser.parse_args()
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(asctime)s %(name)s %(levelname)s %(message)s")
    try:
        asyncio.run(_main(args.host, args.port))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
