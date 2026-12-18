# PlatformIO extra script (platformio.ini: extra_scripts = post:tools/upload_guard.py).
# Around "upload": park the HAT bus first, then check that the firmware really
# started and free G0 if a HAT stranded the board in download mode (hatfix.py).
import os
import sys

Import("env")  # noqa: F821  (provided by SCons)

sys.path.insert(0, os.path.join(env.subst("$PROJECT_DIR"), "tools"))  # noqa: F821
import hatfix  # noqa: E402


def _port(env):
    return env.subst("$UPLOAD_PORT") or "COM20"


def before_upload(source, target, env):
    hatfix.park(_port(env))


def after_upload(source, target, env):
    if not hatfix.ensure(_port(env)):
        env.Exit(1)


env.AddPreAction("upload", before_upload)  # noqa: F821
env.AddPostAction("upload", after_upload)  # noqa: F821
