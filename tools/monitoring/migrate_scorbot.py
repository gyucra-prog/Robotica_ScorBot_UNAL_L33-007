from pathlib import Path
import os
import re

workspace = Path.cwd().resolve()
parent = workspace.parent

old_package = workspace / "src" / "robot_description"
new_package = workspace / "src" / "scorbot_simulation"
new_workspace = parent / "scorbot_ws"

if workspace.name != "robot_description_ws":
    raise SystemExit(f"Workspace inesperado: {workspace}")

if not old_package.is_dir():
    raise SystemExit(f"No existe el paquete: {old_package}")

if new_package.exists():
    raise SystemExit(f"Ya existe el destino: {new_package}")

if new_workspace.exists():
    raise SystemExit(f"Ya existe el workspace destino: {new_workspace}")

replacements = [
    (
        "get_package_share_directory('robot_description')",
        "get_package_share_directory('scorbot_simulation')"
    ),
    (
        'get_package_share_directory("robot_description")',
        'get_package_share_directory("scorbot_simulation")'
    ),
    ("package://robot_description/", "package://scorbot_simulation/"),
    ("package://robot_description", "package://scorbot_simulation"),
    ("$(find robot_description)", "$(find scorbot_simulation)"),
]

modified = []

for path in old_package.rglob("*"):
    if not path.is_file():
        continue

    try:
        content = path.read_text(encoding="utf-8")
    except (UnicodeDecodeError, OSError):
        continue

    updated = content

    updated = re.sub(
        r"<name>\s*robot_description\s*</name>",
        "<name>scorbot_simulation</name>",
        updated
    )

    updated = re.sub(
        r"project\s*\(\s*robot_description\s*\)",
        "project(scorbot_simulation)",
        updated
    )

    for old, new in replacements:
        updated = updated.replace(old, new)

    if updated != content:
        path.write_text(updated, encoding="utf-8")
        modified.append(str(path.relative_to(workspace)))

package_xml = old_package / "package.xml"
cmake_file = old_package / "CMakeLists.txt"

if "scorbot_simulation" not in package_xml.read_text(encoding="utf-8"):
    raise SystemExit("No se actualizó correctamente package.xml")

if "project(scorbot_simulation)" not in cmake_file.read_text(encoding="utf-8"):
    raise SystemExit("No se actualizó correctamente CMakeLists.txt")

print("Archivos actualizados:")
for item in modified:
    print(f"  {item}")

old_package.rename(new_package)
print(f"\nPaquete: {new_package}")

for directory in ("build", "install", "log"):
    source = workspace / directory
    backup = workspace / f"{directory}_pre_migration"

    if source.exists():
        if backup.exists():
            raise SystemExit(f"Ya existe el respaldo: {backup}")
        source.rename(backup)
        print(f"Respaldo: {backup.name}")

workspace.rename(new_workspace)

print("\nMigración completada.")
print(f"Nuevo workspace: {new_workspace}")
print(f"Nuevo paquete: {new_package}")
