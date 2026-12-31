Import("env")
from pathlib import Path
import re

config = (Path(env.subst("$PROJECT_DIR")) / "include" / "config.h").read_text(encoding="utf-8-sig")
match = re.search(r'^\s*#define\s+OTA_PASSWORD\s+"([A-Za-z0-9_-]{12,64})"\s*$', config, re.M)
if not match or match.group(1) == "CHANGE_THIS_PASSWORD":
    raise ValueError("Set a unique 12-64 character OTA_PASSWORD in include/config.h")
env.Append(UPLOADERFLAGS=["--auth=" + match.group(1)])
