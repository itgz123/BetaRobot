import os
from pathlib import Path


def third_party_dirs(database):
    build = Path(database).absolute().parent
    app = build.parent
    cache = build / "CMakeCache.txt"
    settings = {}
    if cache.is_file():
        for line in cache.read_text(encoding="utf-8").splitlines():
            key, _, value = line.partition("=")
            settings[key.partition(":")[0]] = value
        app = Path(settings.get("CMAKE_HOME_DIRECTORY", app))
    directories = [app / "BetaRobot/cubemx", app / "BetaRobot/Middlewares", app / "third_party"]
    if settings.get("BETAROBOT_HAL_DIR"):
        directories.append(app / settings["BETAROBOT_HAL_DIR"])
    return tuple(os.path.abspath(directory) + os.sep for directory in directories)
