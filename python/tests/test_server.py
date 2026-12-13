"""End-to-end over real Modbus TCP: the addresses a client uses are the addresses in io_map.md."""

import asyncio
import socket

import pytest
from pymodbus.client import AsyncModbusTcpClient

from mock_plc.io_map import DI, HR, HR_COUNT, IR, IR_COUNT, START_WARN_TIME, UNIT_ID, CellDI, PackML
from mock_plc.server import MockPlc

HEALTHY_CELLS = sum(1 << int(b) for b in (
    CellDI.R1_READY, CellDI.CELL1_GATE_CLOSED, CellDI.CART1A_PRESENT, CellDI.CART1B_PRESENT,
    CellDI.R2_READY, CellDI.CELL2_GATE_CLOSED, CellDI.CART2A_PRESENT, CellDI.CART2B_PRESENT))


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture
async def plc_and_client():
    plc = MockPlc("127.0.0.1", free_port())
    await plc.start()
    client = AsyncModbusTcpClient("127.0.0.1", port=plc.port)
    assert await client.connect()
    yield plc, client
    client.close()
    await plc.stop()


async def write_plant(client, di_bits: set[DI], hb: int) -> None:
    hr = [0] * HR_COUNT
    hr[HR.PLANT_DI] = sum(1 << int(b) for b in di_bits)
    hr[HR.PLANT_HEARTBEAT] = hb
    hr[HR.CELL_DI] = HEALTHY_CELLS
    rr = await client.write_registers(0, hr, device_id=UNIT_ID)
    assert not rr.isError()


async def read_plc(client) -> list[int]:
    rr = await client.read_input_registers(0, count=IR_COUNT, device_id=UNIT_ID)
    assert not rr.isError()
    return rr.registers


async def test_holding_register_write_reads_back(plc_and_client):
    _, client = plc_and_client
    values = list(range(1, HR_COUNT + 1))
    await client.write_registers(0, values, device_id=UNIT_ID)
    rr = await client.read_holding_registers(0, count=HR_COUNT, device_id=UNIT_ID)
    assert rr.registers == values


async def test_out_of_range_is_illegal_address(plc_and_client):
    _, client = plc_and_client
    assert (await client.read_input_registers(IR_COUNT, count=1, device_id=UNIT_ID)).isError()
    assert (await client.write_register(HR_COUNT, 1, device_id=UNIT_ID)).isError()
    assert (await client.read_coils(0, count=1, device_id=UNIT_ID)).isError()


async def test_plc_heartbeat_moves(plc_and_client):
    _, client = plc_and_client
    a = (await read_plc(client))[IR.PLC_HEARTBEAT]
    await asyncio.sleep(0.1)
    b = (await read_plc(client))[IR.PLC_HEARTBEAT]
    assert a != b


class Ticker:
    """Writes the plant image with a moving heartbeat every 20 ms, like Godot does."""

    def __init__(self, client):
        self.client, self.hb = client, 0

    async def run(self, bits: set[DI], seconds: float) -> list[int]:
        end = asyncio.get_running_loop().time() + seconds
        while True:
            self.hb += 1
            await write_plant(self.client, bits, self.hb)
            await asyncio.sleep(0.02)
            if asyncio.get_running_loop().time() >= end:
                return await read_plc(self.client)

    async def power_up_reset(self) -> None:
        """Before the plant connects the input image is all zeros (e-stop not OK),
        so the PLC powers up aborted. An operator reset clears it."""
        ir = await self.run({DI.ESTOP_OK}, 0.1)
        assert ir[IR.PACKML_STATE] == PackML.ABORTED
        await self.run({DI.ESTOP_OK, DI.PB_RESET}, 0.05)
        ir = await self.run({DI.ESTOP_OK}, 1.1)
        assert ir[IR.PACKML_STATE] == PackML.STOPPED


async def test_power_up_is_aborted_on_estop(plc_and_client):
    _, client = plc_and_client
    await asyncio.sleep(0.05)
    ir = await read_plc(client)
    assert ir[IR.PACKML_STATE] == PackML.ABORTED
    assert ir[IR.FIRST_FAULT] == 100


async def test_start_over_modbus_reaches_execute(plc_and_client):
    _, client = plc_and_client
    t = Ticker(client)
    await t.power_up_reset()
    ir = await t.run({DI.ESTOP_OK, DI.PB_START}, 0.1)
    assert ir[IR.PACKML_STATE] == PackML.STARTING
    ir = await t.run({DI.ESTOP_OK}, START_WARN_TIME + 0.2)
    assert ir[IR.PACKML_STATE] == PackML.EXECUTE


async def test_comms_loss_when_plant_goes_quiet(plc_and_client):
    _, client = plc_and_client
    t = Ticker(client)
    await t.power_up_reset()
    await asyncio.sleep(1.2)  # plant stops writing
    ir = await read_plc(client)
    assert ir[IR.PACKML_STATE] == PackML.ABORTED
    assert ir[IR.FIRST_FAULT] == 110
