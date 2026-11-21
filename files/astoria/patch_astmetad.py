"""Keep competition mode until the robot restarts (PSC Robotics).

Astoria's astmetad takes competition mode (mode, zone, arena, game timeout, WiFi off)
from a competition USB's astoria.json, and drops it as soon as the USB is removed. A
team could then leave competition mode during a match by pulling the stick out. This
patches astmetad so that:

- removing a competition USB keeps its settings until the robot restarts, and
- plugging in a new competition USB replaces them (Astoria otherwise ignores a
  second one while it has one).

psc-statusd (LED and battery alarm) and psc-gamepadd (Bluetooth) follow the same rule.

Usage: python patch_astmetad.py <path to astoria/astmetad/metadata_manager.py>
"""
import sys
from pathlib import Path

path = Path(sys.argv[1])
text = path.read_text()
if "PSC Robotics: competition mode" in text:
    print("already patched")
    sys.exit(0)

# A new competition USB replaces the last one's settings.
old_insert = '''                if self._lifecycles[disk_type] is None:
                    LOGGER.debug(f"Starting lifecycle for {uuid}")'''
new_insert = '''                # PSC Robotics: competition mode lasts until restart, and a new
                # competition USB replaces the last one's settings.
                if self._lifecycles[disk_type] is None or disk_type is DiskType.METADATA:
                    LOGGER.debug(f"Starting lifecycle for {uuid}")'''

# Removing a competition USB keeps its settings until the robot restarts.
old_remove = '''                lifecycle = self._lifecycles[disk_type]
                if lifecycle is not None and lifecycle._uuid == disk_info.uuid:'''
new_remove = '''                lifecycle = self._lifecycles[disk_type]
                if disk_type is DiskType.METADATA and self._running_psc():
                    LOGGER.info(
                        "Competition USB removed: competition mode stays until "
                        "the robot restarts",
                    )
                elif lifecycle is not None and lifecycle._uuid == disk_info.uuid:'''

# astmetad also "removes" every disk when it stops; that must still work.
old_main = '''        for uuid, info in self._cur_disks.items():
            asyncio.ensure_future(self.handle_disk_removal(uuid, info))'''
new_main = '''        self._psc_stopping = True
        for uuid, info in self._cur_disks.items():
            asyncio.ensure_future(self.handle_disk_removal(uuid, info))'''

helper_anchor = '''    async def handle_mutation_request('''
helper = '''    def _running_psc(self) -> bool:
        """Whether astmetad is running, not stopping (PSC Robotics)."""
        return not getattr(self, "_psc_stopping", False)

    async def handle_mutation_request('''

for old, new in ((old_insert, new_insert), (old_remove, new_remove), (old_main, new_main),
                 (helper_anchor, helper)):
    assert text.count(old) == 1, "metadata_manager.py has changed: check competition mode by hand"
    text = text.replace(old, new)
assert "from astoria.common.disks import DiskInfo, DiskType, DiskUUID" in text
path.write_text(text)
print("patched")
