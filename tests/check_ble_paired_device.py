"""配对记录只读查找，连接前无需创建 GATT 或删除配对。"""
import asyncio
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import AsyncMock, patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'pid_tuner'))
import ble_transport as bt

address = 'F8:E3:A1:49:B2:71'
events = []

class Bluetooth:
    # 故意不提供 from_bluetooth_address_async，查询阶段不应打开 GATT。
    @staticmethod
    def get_device_selector_from_pairing_state(paired):
        assert paired is True
        return '(paired=true)'

class Record:
    def __init__(self, name, paired=True):
        self.name = name
        self.pairing = SimpleNamespace(is_paired=paired)

class Information:
    records = []
    @classmethod
    async def find_all_async(cls, selector, properties, kind):
        assert selector == '(paired=true) AND System.Devices.Aep.DeviceAddress:="f8:e3:a1:49:b2:71"'
        assert kind == 'AEP'
        events.append(('query-cache', selector))
        return cls.records

async def main():
    Information.records = [Record('HC-05')]
    device = await bt.find_windows_paired_device(address)
    assert device.address == address and device.name == 'HC-05'
    Information.records = []; events.clear()
    assert await bt.find_windows_paired_device(address) is None
    assert len(events) == 1 and events[0][0] == 'query-cache'
    Information.records = [Record('HC-05', paired=False)]
    assert await bt.find_windows_paired_device(address) is None
    selected = Record('HC-05')
    selected.pairing.unpair_async = AsyncMock(return_value=SimpleNamespace(status=0))
    Information.records = [selected]
    assert await bt.find_windows_paired_device(address) is not None
    selected.pairing.unpair_async.assert_not_awaited()
    with patch.object(bt.asyncio, 'sleep', new_callable=AsyncMock):
        await bt._repair_windows_pairing(address)
    selected.pairing.unpair_async.assert_awaited_once()
    selected.name = 'Another device'
    selected.pairing.unpair_async.reset_mock()
    try:
        await bt._repair_windows_pairing(address)
    except IOError:
        pass
    else:
        raise AssertionError('repair must reject a non-HC-05 record')
    selected.pairing.unpair_async.assert_not_awaited()

with patch.dict(sys.modules, {
    'winrt.windows.devices.bluetooth': SimpleNamespace(BluetoothLEDevice=Bluetooth),
    'winrt.windows.devices.enumeration': SimpleNamespace(DeviceInformation=Information,
        DeviceInformationKind=SimpleNamespace(ASSOCIATION_ENDPOINT='AEP'),
        DeviceUnpairingResultStatus=SimpleNamespace(UNPAIRED=0, ALREADY_UNPAIRED=1))}):
    asyncio.run(main())
print('PASS: exact address lookup preserves pairing; manual repair only unpairs the selected HC-05')
