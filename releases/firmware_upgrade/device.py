"""Bind the reusable workflow to each release's reviewed USB deployment contract."""
import importlib.util
from pathlib import Path
import re
import sys
import time
from types import ModuleType

from pipeline import Bundle, UpgradeError, read_json, sha256


def inside(root, path):
    root, path = Path(root).resolve(), Path(path).resolve()
    if not path.is_relative_to(root):
        raise UpgradeError('Path is outside its expected project directory')
    return path


def dependency_hashes(module, root):
    """Imported previous releases are not all registered in sys.modules."""
    pending, visited, result = [module], set(), {}
    while pending:
        item = pending.pop()
        if id(item) in visited:
            continue
        visited.add(id(item))
        file = getattr(item, '__file__', None)
        if not file:
            continue
        path = Path(file).resolve()
        if not path.is_relative_to(root):
            continue
        result[path.relative_to(root).as_posix()] = sha256(path.read_bytes())
        pending.extend(value for value in vars(item).values() if isinstance(value, ModuleType))
    return result


def load_bundle(root, release_path):
    """File-only preflight. No serial enumeration, connection or reset."""
    root = Path(root).resolve()
    release_path = inside(root/'releases', release_path)
    release = read_json(release_path)
    firmware = release['firmware']
    version = firmware['version']
    if not re.fullmatch(r'0\.3\.[0-9]+', version) or int(version.split('.')[-1]) < 15:
        raise UpgradeError('A reviewed 0.3.15-or-later deployment contract is required')
    source = inside(root/'outputs/firmware', root/firmware['source'])
    if source.name != 'servo-console-'+version:
        raise UpgradeError('Release source/version mismatch')
    manifest_path = source/'artifacts/manifest.json'
    manifest = read_json(manifest_path)
    if (manifest['build'] != 'roarm-servo-console-'+version
            or manifest['image_sha256'] != firmware['sha256']
            or manifest['image_bytes'] != firmware['bytes']):
        raise UpgradeError('Release and artifact manifest mismatch')
    hashes = manifest['source_hashes']
    if 'host/deploy_manual_range.py' not in hashes or 'host/settled-rom.cfg' not in hashes:
        raise UpgradeError('Deployment adapter and ROM configuration must be source-bound')
    for relative, expected in hashes.items():
        path = inside(source, source/relative)
        if sha256(path.read_bytes()) != expected:
            raise UpgradeError('Release source hash mismatch: '+relative)
    image_path = source/'artifacts'/('roarm-servo-console-'+version+'.bin')
    image = image_path.read_bytes()
    if sha256(image) != firmware['sha256'] or len(image) != firmware['bytes']:
        raise UpgradeError('Firmware image hash/size mismatch')
    sys.dont_write_bytecode = True
    spec = importlib.util.spec_from_file_location('approved_upgrade_adapter', source/'host/deploy_manual_range.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    for name in ('prepare', 'load_flash_dependencies', 'workbench_idle', 'preflight_usb', 'verify_usb_boot'):
        if not callable(getattr(module, name, None)):
            raise UpgradeError('Missing reviewed deployment contract: '+name)
    current, prepared_image, layout, _, identity = module.prepare()
    if (prepared_image != image or module.BUILD != manifest['build']
            or layout.get('supply_mode') != 'usb_only'
            or layout.get('write_offset') != 0x10000
            or layout.get('candidate_build') != manifest['build']
            or layout.get('backup_sha256') != sha256(current)):
        raise UpgradeError('Reviewed application plan mismatch')
    bindings = dict(release_relative=release_path.relative_to(root).as_posix(),
                    release_sha256=sha256(release_path.read_bytes()),
                    artifact_manifest_sha256=sha256(manifest_path.read_bytes()),
                    dependencies=dependency_hashes(module, root),
                    source_hashes=hashes,
                    tool_hashes={name:sha256((Path(__file__).parent/name).read_bytes())
                                 for name in ('pipeline.py', 'device.py', 'upgrade.py')})
    bundle = Bundle(current, image, layout, identity, version, bindings)
    bundle.validate()
    return bundle, module, release


class Device:
    def __init__(self, module, bundle):
        self.module, self.bundle = module, bundle
        self.link = self.esp = None

    def open(self, resume):
        self.module.load_flash_dependencies()
        self.module.workbench_idle()
        import esptool.loader
        esptool.loader.WRITE_BLOCK_ATTEMPTS = 1
        self.link = self.module.helpers.SerialTransport()
        # A completed write may still be running the ROM stub. There is no
        # application voltage sensor in that state; the CLI requires fresh
        # confirmation of USB-only preparation for this verification attempt.
        return None if resume else self.module.preflight_usb(self.link)

    def connect(self):
        from esptool.targets.esp32 import ESP32ROM
        rom = ESP32ROM(self.link.link, baud=115200)
        rom.connect(mode='default_reset', attempts=1)
        identity = self.bundle.identity
        if (rom.get_chip_description() != identity['chip']
                or rom.get_chip_revision() != identity['revision']
                or rom.get_secure_boot_enabled() or rom.get_flash_encryption_enabled()):
            raise UpgradeError('Chip identity or security configuration changed')
        self.esp = rom.run_stub()
        if hex(self.esp.flash_id()) != identity['flash_id_hex']:
            raise UpgradeError('Flash identity changed')
        self.esp.flash_set_parameters(len(self.bundle.current))

    @property
    def FLASH_WRITE_SIZE(self):
        return self.esp.FLASH_WRITE_SIZE

    def change_baud(self, baud):
        self.esp.change_baud(baud)

    def read_flash(self, offset, size):
        return self.esp.read_flash(offset, size)

    def flash_md5sum(self, offset, size):
        return self.esp.flash_md5sum(offset, size)

    def flash_defl_begin(self, size, compressed, offset):
        return self.esp.flash_defl_begin(size, compressed, offset)

    def flash_defl_block(self, data, index):
        return self.esp.flash_defl_block(data, index)

    def hard_reset(self):
        self.esp.hard_reset()

    def verify_boot(self):
        self.link.link.timeout = .1
        self.link.link.write_timeout = .5
        time.sleep(1)
        return self.module.verify_usb_boot(self.link)

    def close(self):
        if self.link is not None:
            self.link.close()
