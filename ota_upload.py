Import("env")
from pathlib import Path
import re

root = Path(env.subst("$PROJECT_DIR"))
password_file = root / "ota_password.txt"
secrets_file = root / "include" / "secrets.h"
if password_file.is_file():
    password = password_file.read_text(encoding="utf-8-sig").strip()
elif secrets_file.is_file():
    match = re.search(r'^\s*#define\s+OTA_PASSWORD\s+"([^"]+)"',
                      secrets_file.read_text(encoding="utf-8-sig"), re.M)
    password = match.group(1) if match else ""
else:
    password = ""
if password:
    env.Append(UPLOADERFLAGS=["--auth=" + password, "--host_port=29040"])
