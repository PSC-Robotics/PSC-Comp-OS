"""Let a new competition USB replace the last one (PSC Robotics).

Astoria's astmetad takes competition mode (mode, zone, arena, game timeout, WiFi off)
from a competition USB's astoria.json, and ignores a second competition USB while it
has one. This patches astmetad so that:

- plugging in a new competition USB (such as the other zone's) replaces the last
  one's settings completely, and
- if the competition USB in use is removed while another is still plugged in, the
  other one's settings are used.

Removing the last competition USB ends competition mode, as in Astoria. psc-statusd
flashes the LED yellow when one is plugged in and orange when it's removed.

Usage: python patch_astmetad.py <path to astoria/astmetad/metadata_manager.py>
"""
import sys
from pathlib import Path

path = Path(sys.argv[1])
text = path.read_text()
if "PSC Robotics: competition USB" in text:
    print("already patched")
    sys.exit(0)

# A new competition USB replaces the last one's settings.
old_insert = '''                if self._lifecycles[disk_type] is None:
                    LOGGER.debug(f"Starting lifecycle for {uuid}")'''
new_insert = '''                # PSC Robotics: competition USB - a new one replaces the last one.
                if self._lifecycles[disk_type] is None or disk_type is DiskType.METADATA:
                    LOGGER.debug(f"Starting lifecycle for {uuid}")'''

# Removing the competition USB in use falls back to another that's still plugged in.
old_remove = '''                if lifecycle is not None and lifecycle._uuid == disk_info.uuid:
                    self._lifecycles[disk_type] = None
                    self.update_status()'''
new_remove = '''                if lifecycle is not None and lifecycle._uuid == disk_info.uuid:
                    self._lifecycles[disk_type] = None
                    if disk_type is DiskType.METADATA and self._running_psc():
                        for other_uuid, other in self._cur_disks.items():
                            if other.disk_type is DiskType.METADATA:
                                LOGGER.info(f"Using competition USB {other_uuid} instead")
                                self._lifecycles[disk_type] = lifecycle_class(
                                    other_uuid,
                                    other,
                                    self.config,
                                )
                    self.update_status()'''

# astmetad also "removes" every disk when it stops; don't fall back then.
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
    assert text.count(old) == 1, "metadata_manager.py has changed: check competition USBs by hand"
    text = text.replace(old, new)
assert "from astoria.common.disks import DiskInfo, DiskType, DiskUUID" in text
path.write_text(text)
print("patched")
