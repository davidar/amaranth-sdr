"""The deprecated amaranth_ieee802154 name: warns once, every submodule is the amaranth_zigbee module object."""
import subprocess
import sys


def test_old_name_warns_and_aliases_submodules():
    code = (
        "import warnings\n"
        "with warnings.catch_warnings(record=True) as w:\n"
        "    warnings.simplefilter('always')\n"
        "    import amaranth_ieee802154.rx, amaranth_ieee802154.fold\n"
        "    from amaranth_ieee802154.mac import FrameParse\n"
        "    import amaranth_ieee802154\n"
        "import amaranth_zigbee.rx, amaranth_zigbee.fold, amaranth_zigbee.mac\n"
        "dep = [x for x in w if issubclass(x.category, DeprecationWarning) and 'amaranth_zigbee' in str(x.message)]\n"
        "assert len(dep) == 1, [str(x.message) for x in w]\n"
        "assert amaranth_ieee802154.rx is amaranth_zigbee.rx\n"
        "assert amaranth_ieee802154.fold.ZigbeeRxBank is amaranth_zigbee.fold.ZigbeeRxBank\n"
        "assert FrameParse is amaranth_zigbee.mac.FrameParse\n"
        "assert amaranth_ieee802154.__version__ == amaranth_zigbee.__version__\n"
        "try:\n"
        "    import amaranth_ieee802154.nosuchmodule\n"
        "except ModuleNotFoundError:\n"
        "    pass\n"
        "else:\n"
        "    raise AssertionError('missing submodule imported')\n"
    )
    subprocess.run([sys.executable, "-c", code], check=True, env=_env())


def _env():
    import os
    env = dict(os.environ)
    src = [p for p in sys.path if p.endswith("src")]
    env["PYTHONPATH"] = os.pathsep.join(src + [env.get("PYTHONPATH", "")])
    return env
