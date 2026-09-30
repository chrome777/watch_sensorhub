#!/usr/bin/env python3
"""
generate_sdk.py — SensorHub SDK 打包脚本

用法:
  python3 generate_sdk.py [project_root] [--config sdk_config_xxx.json] [-v]

逻辑（不在 json 里硬编码路径/宏）：
  1. 解析 config/<board>/<product>/config.mak, 得到已启用的 CONFIG_*=y 集合
  2. 解析 project_root/meson.build, 提取顶层 subdir()，剔除 test,
     得到需要参与 SDK 的源码子目录列表
  3. config/ 整树拷贝
  4. sdk/libs/ 分四路收集：
     a) sasos/<board>/libsasos.a
     b) build_dir 下 lib*.a / lib*.a.p 编译产物（排除 test、opensource 源码目录）
     c) 对每个启用的 CONFIG_<DRV>，在 sensor_drv 子目录中搜索 .a
     d) libsensoralg/ 预编译 ROM 库及 custom 下启用的组件库
  5. sdk/objs/ 直接从 build_dir/sensorhub.elf.p/ 拷贝，排除 version.c.o, config 及 opensource .o
  6. sdk/include/ 按固定规则从子目录名推断(include、interface、boards/...)
  7. custom/(opensource_components)+ root_files + tools/ + shell/<name>.sh
"""

import re
import sys
import glob
import json
import shutil
import argparse
from pathlib import Path

# ---------------------------------------------------------------------------
# CONFIG_ -> sensor_drv 子目录  （脚本内置，不出现在 json）
# 值可以是：
#   str  — 驱动目录，用默认 glob: *_lib/sensorhub_alg_riscv/**/*.a
#   dict — {"dir": "...", "glob": "相对驱动目录的 glob pattern"}
# ---------------------------------------------------------------------------
DRV_LIB_MAP: dict[str, str | dict] = {
    # HR 传感器：*_lib/sensorhub_alg_riscv/**/*.a
    "CONFIG_PAH8151HU": "sensor_drv/hr_sensor/pah815x",
    "CONFIG_VC9213":    "sensor_drv/hr_sensor/vc9213",
    "CONFIG_VC9202":    "sensor_drv/hr_sensor/vc9202",
    "CONFIG_PAH8112ES": "sensor_drv/hr_sensor/pah8112es",
    "CONFIG_BD1688":    "sensor_drv/hr_sensor/bd1688",
    "CONFIG_HRS3300":   "sensor_drv/hr_sensor/hrs3300",
    "CONFIG_HX3918":    "sensor_drv/hr_sensor/hx3918",

    # 磁传感器：lib/*.a（扁平一级，无 sensorhub_alg_riscv 子树）
    "CONFIG_QMC6308":   {"dir": "sensor_drv/msensor/qmc6308", "glob": "lib/*.a"},
}

# sdk/include/ 目标路径 -> 源子目录  （固定规则，不出现在 json）
INCLUDE_MAP: dict[str, str] = {
    "":                      "include",
    "interface":             "interface",
    "boards/common/include": "boards/common/include",
    "component/include":     "component/include",
    "libsensoralg":          "libsensoralg",
    "libsensoralg/include":  "libsensoralg/include",
    "rpc":                   "rpc",
    "sasos":                 "sasos/watchone",
    "sensor_drv":            "sensor_drv",
}

# meson.build 中排除不进 SDK 的 subdir
SUBDIR_EXCLUDES = {"test"}   # sasos 以 .a 形式提供，不需要源码目录

# 固定拷贝到 sdk release 根目录的文件（相对 project_root）
ROOT_FILES = [
    "sensorhub.lds",
    "riscv-none-elf.txt",
    "version.c.in",
    "board_config.h",
    "build.json",
    "Makefile"
]

# tools/ 目录（相对 project_root）
TOOLS_SRC = "tools"
PREBUILTS_SRC = "prebuilts"

# version.c.o 的文件名特征（含路径 hash，用前缀匹配）
VERSION_OBJ_PATTERN = re.compile(r".*version\.c\.o$")


# ---------------------------------------------------------------------------
# config.mak 解析
# ---------------------------------------------------------------------------

def parse_config_mak(mak_path: Path) -> dict[str, str]:
    result: dict[str, str] = {}
    if not mak_path.exists():
        print(f"  [warn] config.mak not found: {mak_path}")
        return result
    for line in mak_path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        m = re.match(r"^([A-Za-z0-9_]+)\s*=\s*(\S+)", line)
        if m:
            result[m.group(1)] = m.group(2)
    return result


def enabled_configs(mak: dict[str, str]) -> set[str]:
    return {k for k, v in mak.items() if k.startswith("CONFIG_") and v == "y"}


# ---------------------------------------------------------------------------
# meson.build subdir 提取
# ---------------------------------------------------------------------------

def extract_subdirs(meson_build: Path, excludes: set[str]) -> list[str]:
    """
    从 meson.build 中提取所有 subdir('xxx') 调用，
    剔除 excludes 集合中的条目，返回有序列表。
    """
    subdirs: list[str] = []
    if not meson_build.exists():
        return subdirs
    text = meson_build.read_text(encoding="utf-8")
    for m in re.finditer(r"\bsubdir\(\s*['\"]([^'\"]+)['\"]\s*\)", text):
        name = m.group(1)
        if name not in excludes:
            subdirs.append(name)
    return subdirs


# ---------------------------------------------------------------------------
# 库收集
# ---------------------------------------------------------------------------

def collect_build_libs(build_dir: Path, opensource_src_rels: list[str]) -> list[Path]:
    """
    从 build_dir 递归收集编译产物 lib*.a 及对应 lib*.a.p 目录。

    排除规则：
      - test/ 子目录（始终排除）
      - opensource_components 中 src_rel 对应的构建子目录
        （这些以源码形式发布，客户自己编译，不需要打包 .a)

    例: src_rel = "libsensoralg/custom/epicaigo/fall_detection"
        build 产物路径 = "libsensoralg/custom/epicaigo/fall_detection/libfall_detection_epicaigo.a"
        -> 排除
        src_rel = "libsensoralg/custom/epicaigo/twotap"（不在 opensource 里）
        build 产物路径 = "libsensoralg/custom/epicaigo/twotap/libtwotap_epicaigo.a"
        -> 保留，打包进 sdk/libs/
    """
    opensource_posix = [Path(r).as_posix() for r in opensource_src_rels]

    def _skip(rel: str) -> bool:
        if rel.startswith("test/") or rel.startswith("sdk/"):
            return True
        return any(
            rel == osp or rel.startswith(osp + "/") or ("/" + osp + "/") in rel or rel.endswith("/" + osp)
            for osp in opensource_posix
        )

    libs: list[Path] = []
    for pattern, want in (("lib*.a", Path.is_file), ("lib*.a.p", Path.is_dir)):
        for p in sorted(build_dir.rglob(pattern)):
            rel = p.relative_to(build_dir).as_posix()
            if not _skip(rel) and want(p):
                libs.append(p)
    return libs


def is_opensource_path(rel_path: str | Path, opensource_src_rels: list[str] | None) -> bool:
    """判断路径 rel_path 是否位于 opensource_components 列表中"""
    if not opensource_src_rels:
        return False
    rel_posix = Path(rel_path).as_posix()
    opensource_posix = [Path(r).as_posix() for r in opensource_src_rels]
    return any(
        rel_posix == osp or rel_posix.startswith(osp + "/") or ("/" + osp + "/") in rel_posix or rel_posix.endswith("/" + osp)
        for osp in opensource_posix
    )


def collect_drv_libs(project_root: Path, enabled: set[str], opensource_src_rels: list[str] | None = None) -> list[Path]:
    """
    对 DRV_LIB_MAP 中每个启用的 CONFIG_, 在对应驱动目录下搜索 .a 文件。

    DRV_LIB_MAP 值格式：
      str  -> 驱动目录，使用默认 glob: *_lib/sensorhub_alg_riscv/**/*.a
      dict -> {"dir": "驱动目录", "glob": "相对驱动目录的 glob pattern"}
    """
    found: list[Path] = []
    for cfg_key, entry in DRV_LIB_MAP.items():
        if cfg_key not in enabled:
            continue
        if isinstance(entry, dict):
            drv_rel      = entry["dir"]
            glob_pattern = entry["glob"]
            recursive    = "**" in glob_pattern
        else:
            drv_rel      = entry
            glob_pattern = "*_lib/sensorhub_alg_riscv/**/*.a"
            recursive    = True

        drv_dir = project_root / drv_rel
        if not drv_dir.exists():
            print(f"  [warn] drv dir not found: {drv_dir}")
            continue

        matches = sorted(glob.glob(str(drv_dir / glob_pattern), recursive=recursive))
        if not matches:
            print(f"  [info] {cfg_key}: no .a found ({drv_rel}/{glob_pattern})")
        for m in matches:
            p = Path(m)
            rel_p = p.relative_to(project_root).as_posix()

            # 排除开源组件路径
            if is_opensource_path(rel_p, opensource_src_rels):
                print(f"  [drv-lib] skip opensource: {rel_p}")
                continue

            if p not in found:
                found.append(p)
                print(f"  [drv-lib] {cfg_key} -> {rel_p}")
    return found


def collect_libsensoralg_libs(
    project_root: Path,
    build_dir: Path,
    board: str,
    enabled: set[str],
    opensource_src_rels: list[str] | None = None,
) -> list[Path]:
    """
    统一收集 libsensoralg/ 目录下的所有预编译 .a 库：
      1. lib/<board>_sensoralg_riscv/*.a (板级/ROM 预编译算法库)
      2. custom/<vendor>/<comp>/lib/*.a (CONFIG 启用的第三方/自定义组件预编译库)
    自动排除开源组件 (opensource_components)。
    """
    found: list[Path] = []

    # 1. 板级预编译库
    board_lib_dir = project_root / "libsensoralg" / "lib" / f"{board}_sensoralg_riscv"
    if board_lib_dir.exists():
        for p in sorted(board_lib_dir.glob("*.a")):
            if not p.is_file():
                continue
            rel_p = p.relative_to(project_root).as_posix()
            if is_opensource_path(rel_p, opensource_src_rels):
                print(f"  [libsensoralg-lib] skip opensource: {rel_p}")
                continue
            if p not in found:
                found.append(p)
                print(f"  [libsensoralg-board] {rel_p}")
    else:
        print(f"  [info] libsensoralg board lib dir not found: {board_lib_dir.relative_to(project_root)}")

    # 2. custom 源码下的三方库
    for comp_dir in discover_enabled_custom_dirs(project_root, build_dir, enabled):
        rel_comp = comp_dir.relative_to(project_root).as_posix()

        # 排除开源组件目录
        if is_opensource_path(rel_comp, opensource_src_rels):
            print(f"  [libsensoralg-custom] skip opensource comp: {rel_comp}")
            continue

        lib_dir = comp_dir / "lib"
        if not lib_dir.is_dir():
            continue

        for p in sorted(lib_dir.glob("*.a")):
            if not p.is_file():
                continue
            rel_p = p.relative_to(project_root).as_posix()

            # 排除开源组件库文件
            if is_opensource_path(rel_p, opensource_src_rels):
                print(f"  [libsensoralg-custom] skip opensource file: {rel_p}")
                continue

            if p not in found:
                found.append(p)
                print(f"  [libsensoralg-custom] {rel_p}")

    return found


# 解析 custom/<vendor>/meson.build 中 CONFIG_* <-> subdir('xxx') 映射
_CUSTOM_CONFIG_SUBDIR_RE = re.compile(
    r"config_data\.has\(\s*['\"](CONFIG_[A-Za-z0-9_]+)['\"]\s*\)"
    r".*?subdir\(\s*['\"]([^'\"]+)['\"]\s*\)",
    re.DOTALL,
)


def discover_enabled_custom_dirs(
    project_root: Path, build_dir: Path, enabled: set[str]
) -> list[Path]:
    """
    结合 config.mak 的 CONFIG_*=y 与 build_dir 实际产物，
    找出启用的 libsensoralg/custom/<vendor>/<comp> 源码目录。

    规则：
      1. 解析各 vendor/meson.build 中 CONFIG_* -> subdir('comp')
      2. CONFIG 启用的组件计入候选
      3. 若 build_dir 下存在对应 libsensoralg/custom/... 目录，再与之求交
         (确认本次编译真正用到); build 树不存在时退化为仅按 CONFIG
    """
    custom_root = project_root / "libsensoralg" / "custom"
    if not custom_root.exists():
        return []

    config_dirs: set[Path] = set()
    build_dirs: set[Path] = set()

    for vendor_dir in sorted(p for p in custom_root.iterdir() if p.is_dir()):
        meson = vendor_dir / "meson.build"
        if meson.exists():
            text = meson.read_text(encoding="utf-8")
            for m in _CUSTOM_CONFIG_SUBDIR_RE.finditer(text):
                cfg_key, comp_name = m.group(1), m.group(2)
                if cfg_key in enabled:
                    comp = vendor_dir / comp_name
                    if comp.is_dir():
                        config_dirs.add(comp)

        build_vendor = build_dir / "libsensoralg" / "custom" / vendor_dir.name
        if build_vendor.exists():
            for comp in build_vendor.iterdir():
                if not comp.is_dir() or comp.name.endswith(".a.p"):
                    continue
                src_comp = vendor_dir / comp.name
                if src_comp.is_dir():
                    build_dirs.add(src_comp)

    if build_dirs:
        mapped_names = {p.name for p in config_dirs}
        result = (config_dirs & build_dirs) | {
            p for p in build_dirs if p.name not in mapped_names
        }
    else:
        result = config_dirs

    return sorted(result)


def collect_custom_src_libs(
    project_root: Path, build_dir: Path, enabled: set[str]
) -> list[Path]:
    """
    从启用的 libsensoralg/custom 组件源码目录收集 lib/*.a (三方预编译库).

    例: CONFIG_ALG_TWOTAP_DETECTION_EPICAIGO=y 且 out 中有 twotap 产物
        -> libsensoralg/custom/epicaigo/twotap/lib/libgesture.a
    """
    found: list[Path] = []
    for comp_dir in discover_enabled_custom_dirs(project_root, build_dir, enabled):
        lib_dir = comp_dir / "lib"
        if not lib_dir.is_dir():
            continue
        matches = sorted(p for p in lib_dir.glob("*.a") if p.is_file())
        if not matches:
            print(f"  [info] no .a in {comp_dir.relative_to(project_root)}/lib")
            continue
        for p in matches:
            if p not in found:
                found.append(p)
                print(f"  [custom-lib] {p.relative_to(project_root)}")
    return found


# ---------------------------------------------------------------------------
# 文件工具
# ---------------------------------------------------------------------------

def ensure_dir(path: Path):
    path.mkdir(parents=True, exist_ok=True)


def copy_file(src: Path, dst: Path, *, verbose=False):
    ensure_dir(dst.parent)
    shutil.copy2(src, dst)
    if verbose:
        print(f"    {src.relative_to(src.parents[1])}  ->  {dst.name}")


def copy_tree(src: Path, dst: Path, *, include_exts: set | None = None,
              exclude_names: set | None = None, exclude_dirs: set | None = None,
              exclude_path_fn=None, max_depth: int | None = None, verbose=False):
    if not src.exists():
        print(f"  [warn] not found, skip: {src}")
        return
    for item in sorted(src.rglob("*")):
        if not item.is_file():
            continue
        rel = item.relative_to(src)
        depth = len(rel.parent.parts)
        if max_depth is not None and depth > max_depth:
            continue
        if exclude_dirs and any(part in exclude_dirs for part in rel.parts[:-1]):
            continue
        if include_exts and item.suffix not in include_exts:
            continue
        if exclude_names and item.name in exclude_names:
            continue
        # 新增：基于文件完整路径的自定义排除判断
        if exclude_path_fn and exclude_path_fn(item):
            continue
        copy_file(item, dst / rel, verbose=verbose)


def get_src_rel_paths(comp: dict) -> list[str]:
    """统一提取 comp['src_rel'] 为 list[str]，支持 str(目录/文件) 和 list(多目录/多文件)"""
    src_rel = comp.get("src_rel")
    if not src_rel:
        return []
    if isinstance(src_rel, str):
        return [src_rel]
    if isinstance(src_rel, list):
        return [s for s in src_rel if isinstance(s, str)]
    return []


def get_opensource_obj_set(project_root: Path, opensource_comps: list[dict]) -> set[str]:
    """
    根据 opensource_components 目录下真实存在的源码文件(.c/.cpp/.s等)，
    精准推导出属于开源组件的 .o 文件名集合。
    支持 src_rel 为：单个目录、单个文件、文件/目录列表。
    """
    opensource_objs: set[str] = set()
    src_exts = {".c", ".cpp", ".cc", ".cxx", ".s", ".S"}

    for comp in opensource_comps:
        for src_rel in get_src_rel_paths(comp):
            p = project_root / src_rel
            if not p.exists():
                continue

            # 处理单个文件情况
            if p.is_file():
                if p.suffix in src_exts:
                    rel_posix = p.relative_to(project_root).as_posix()
                    obj_name = rel_posix.replace("/", "_") + ".o"
                    opensource_objs.add(obj_name)

            # 处理目录情况
            elif p.is_dir():
                for src_file in p.rglob("*"):
                    if src_file.is_file() and src_file.suffix in src_exts:
                        rel_posix = src_file.relative_to(project_root).as_posix()
                        obj_name = rel_posix.replace("/", "_") + ".o"
                        opensource_objs.add(obj_name)

    return opensource_objs


def generate_clean_component_meson(dst_dir: Path):
    """
    根据 dst_dir 目标目录下实际拷贝过来的所有源码文件，
    重新重构生成干净、通配、无脏依赖的 meson.build。
    """
    src_exts = {".c", ".cpp", ".cc", ".cxx", ".s", ".S"}

    # 递归扫描 dst_dir 下所有实际存在的源码（包含子目录下的源码）
    c_files = sorted(
        p.relative_to(dst_dir).as_posix()
        for p in dst_dir.rglob("*")
        if p.is_file() and p.suffix in src_exts
    )
    if c_files:
        file_list_str = ",\n  ".join(f"'{f}'" for f in c_files)
        content = f"# Auto-generated for SensorHub SDK component\nsrc_ss.add(files(\n  {file_list_str}\n))\n"
        (dst_dir / "meson.build").write_text(content, encoding="utf-8")
        print(f"    [clean-meson] generated meson.build for {dst_dir.name} ({len(c_files)} files)")


def generate_container_meson_builds(custom_root: Path, leaf_component_dirs: set[Path]):
    """
    自底向上递归为 custom 目录下的所有中间容器目录生成 meson.build (包含 subdir)
    """
    if not custom_root.exists():
        return

    # 收集 custom/ 下的所有子目录，并按路径深度从深到浅排序
    all_dirs = sorted(
        [d for d in custom_root.rglob("*") if d.is_dir()] + [custom_root],
        key=lambda p: len(p.parts),
        reverse=True
    )

    for d in all_dirs:
        # 如果是组件叶子目录（已生成 src_ss.add），绝对不能覆写，跳过！
        if d in leaf_component_dirs:
            continue

        # 查找包含 meson.build 的直接子目录
        sub_dirs = sorted(
            sub.name for sub in d.iterdir()
            if sub.is_dir() and (sub / "meson.build").exists()
        )

        ensure_dir(d)
        content = "".join(f"subdir('{s}')\n" for s in sub_dirs) if sub_dirs else "# no subdirectories\n"
        (d / "meson.build").write_text(content, encoding="utf-8")
        print(f"    generated {d.relative_to(custom_root.parent)}/meson.build: {sub_dirs}")


# ---------------------------------------------------------------------------
# 主流程
# ---------------------------------------------------------------------------

def generate_sdk(project_root: Path, cfg: dict, config_path: Path, verbose: bool = False):
    build_dir = project_root / cfg["build_dir"]
    sdk_root  = project_root / cfg["sdk_target_path"]
    elf_p_dir = build_dir / "sensorhub.elf.p"

    sdk_objs_dir = sdk_root / "sdk" / "objs"
    sdk_libs_dir = sdk_root / "sdk" / "libs"
    sdk_inc_dir  = sdk_root / "sdk" / "include"

    print(f"\n{'='*60}")
    print(f"  Generating SDK")
    print(f"  project root : {project_root}")
    print(f"  build dir    : {build_dir}")
    print(f"  sdk output   : {sdk_root}")
    print(f"{'='*60}\n")

    if not build_dir.exists():
        print(f"[error] build_dir not found: {build_dir}\n  Run meson compile first.")
        sys.exit(1)

    if not elf_p_dir.exists():
        print(f"[error] sensorhub.elf.p not found in build_dir")
        sys.exit(1)

    # 清除旧的 sdk 目录
    if sdk_root.exists():
        print(f"[clean] Removing existing sdk: {sdk_root}")
        shutil.rmtree(sdk_root)
    sdk_root.mkdir(parents=True)

    # ------------------------------------------------------------------
    # 0. 解析 config.mak
    # ------------------------------------------------------------------
    board   = cfg.get("board", "WATCHONE").lower()
    product = cfg.get("custom_product", "ASRMICRO_EVB").lower()
    mak_path = project_root / "config" / board / product / "config.mak"
    print(f"[0] Parsing config.mak: config/{board}/{product}/config.mak")
    mak_dict = parse_config_mak(mak_path)
    enabled  = enabled_configs(mak_dict)
    print(f"    {len(enabled)} CONFIG_*=y")

    # ------------------------------------------------------------------
    # 1. 从 meson.build 提取顶层 subdir（剔除 test）
    # ------------------------------------------------------------------
    meson_build = project_root / "meson.build"
    subdirs = extract_subdirs(meson_build, SUBDIR_EXCLUDES)
    print(f"\n[1] meson.build subdirs (excl. test/sasos): {subdirs}")

    # ------------------------------------------------------------------
    # 2. config/ — 只拷贝 config/<board>/<product>/ 对应目录
    # ------------------------------------------------------------------
    config_rel = f"config/{board}/{product}"
    config_src = project_root / config_rel
    config_dst = sdk_root / config_rel
    print(f"\n[2] Copying {config_rel}/ -> config/")
    copy_tree(config_src, config_dst, verbose=verbose)

    config_meson = project_root / "config" / "meson.build"
    if config_meson.exists():
        copy_file(config_meson, sdk_root / "config" / "meson.build", verbose=verbose)

    # ------------------------------------------------------------------
    # 3. sdk/objs/ — 从 sensorhub.elf.p/ 拷贝，排除 version, config 及 opensource .o
    # ------------------------------------------------------------------
    print(f"\n[3] Collecting .o from sensorhub.elf.p/ -> sdk/objs/")
    ensure_dir(sdk_objs_dir)

    opensource_obj_set = get_opensource_obj_set(
        project_root, cfg.get("opensource_components", [])
    )
    config_obj_set = get_opensource_obj_set(
        project_root, [{"src_rel": "config"}]
    )

    obj_count = 0
    skip_config_count = 0
    skip_opensource_count = 0

    for obj in sorted(elf_p_dir.glob("*.o")):
        # 排除 version.c.o
        if VERSION_OBJ_PATTERN.match(obj.name):
            print(f"    skip version: {obj.name}")
            continue

        # 排除步骤 2 config 目录下的所有 .o 文件
        if obj.name in config_obj_set:
            print(f"    skip config: {obj.name}")
            skip_config_count += 1
            continue

        # 排除开源组件目录/文件下的所有 .o 文件
        if obj.name in opensource_obj_set:
            print(f"    skip opensource: {obj.name}")
            skip_opensource_count += 1
            continue

        copy_file(obj, sdk_objs_dir / obj.name, verbose=verbose)
        obj_count += 1

    print(
        f"    copied {obj_count} .o "
        f"(skipped config={skip_config_count}, opensource={skip_opensource_count})"
    )

    # ------------------------------------------------------------------
    # 4. sdk/libs/ — 四路收集
    # ------------------------------------------------------------------
    print(f"\n[4] Collecting .a -> sdk/libs/")
    ensure_dir(sdk_libs_dir)

    # 展开获取所有开源相对路径（支持单文件与列表）
    opensource_src_rels = []
    for c in cfg.get("opensource_components", []):
        opensource_src_rels.extend(get_src_rel_paths(c))

    # 4a. sasos 预编译库：sasos/<board>/libsasos.a
    sasos_lib = project_root / "sasos" / board / "libsasos.a"
    if sasos_lib.exists():
        copy_file(sasos_lib, sdk_libs_dir / sasos_lib.name, verbose=verbose)
        print(f"    [sasos]       {sasos_lib.relative_to(project_root)}")
    else:
        print(f"    [warn] sasos lib not found: {sasos_lib.relative_to(project_root)}")

    # 4b. build_dir 递归编译产物 lib*.a（排除 test、opensource 源码目录）
    build_libs = collect_build_libs(build_dir, opensource_src_rels)
    for p in build_libs:
        dst = sdk_libs_dir / p.name
        if p.is_dir():
            copy_tree(p, dst, verbose=verbose)
        else:
            copy_file(p, dst, verbose=verbose)
    print(f"    [build libs]  {len(build_libs)} artifacts: {[p.name for p in build_libs]}")

    # 4c. sensor_drv 驱动自带 .a（由 config.mak 控制）
    drv_libs = collect_drv_libs(project_root, enabled, opensource_src_rels)
    for p in drv_libs:
        copy_file(p, sdk_libs_dir / p.name, verbose=verbose)
    print(f"    [drv libs]    {len(drv_libs)} files")

    # 4d. libsensoralg 预编译库：lib/<board>_sensoralg_riscv/*.a
    libsensoralg_libs = collect_libsensoralg_libs(project_root, build_dir, board, enabled, opensource_src_rels)
    for p in libsensoralg_libs:
        copy_file(p, sdk_libs_dir / p.name, verbose=verbose)
    print(f"    [libsensoralg] {len(libsensoralg_libs)} files")

    # ------------------------------------------------------------------
    # 5. sdk/include/ — 按 INCLUDE_MAP 拷贝头文件 (剔除开源目录下的 .h)
    # ------------------------------------------------------------------
    print(f"\n[5] Copying headers -> sdk/include/")

    # 仅收集开源组件中属于“目录”的相对路径（排除单个文件配置）
    opensource_dir_rels = []
    for c in cfg.get("opensource_components", []):
        for src_rel in get_src_rel_paths(c):
            p = project_root / src_rel
            if p.is_dir():
                opensource_dir_rels.append(src_rel)

    # 路径过滤回调函数
    def _is_opensource_header(item: Path) -> bool:
        item_rel = item.relative_to(project_root).as_posix()
        return is_opensource_path(item_rel, opensource_dir_rels)

    for dst_rel, src_rel in INCLUDE_MAP.items():
        src = project_root / src_rel
        dst = sdk_inc_dir / dst_rel if dst_rel else sdk_inc_dir
        max_d = 3 if dst_rel == "sensor_drv" else 1

        copy_tree(
            src, dst,
            include_exts={".h"},
            exclude_path_fn=_is_opensource_header,
            max_depth=max_d,
            verbose=verbose
        )

    # ------------------------------------------------------------------
    # 6. custom/ — opensource_components
    # ------------------------------------------------------------------
    print(f"\n[6] Copying opensource_components -> custom/")
    custom_root = sdk_root / "custom"
    ensure_dir(custom_root)

    opensource_comps = [
        c for c in cfg.get("opensource_components", []) if c.get("src_rel")
    ]
    has_opensource = bool(opensource_comps)
    print(f"    opensource_components: {len(opensource_comps)}{'' if has_opensource else ' (none)'}")

    # 记录所有真正的组件叶子目录（避免被后续容器 meson.build 覆写）
    leaf_component_dirs: set[Path] = set()

    for comp in opensource_comps:
        rel_paths = get_src_rel_paths(comp)
        if not rel_paths:
            continue

        # ==============================================================
        # 1. 确定目标放置路径 dst (统一收拢在 sdk/custom/ 下)
        # ==============================================================
        first_src = project_root / rel_paths[0]

        if comp.get("dst_rel"):
            # 显式指定了 dst_rel (例: "common" 或 "custom/driver/msensor/qmc6308")
            dst_rel_clean = comp["dst_rel"].strip("/")
            target_rel = dst_rel_clean if dst_rel_clean.startswith("custom/") else f"custom/{dst_rel_clean}"
            dst = sdk_root / target_rel
        else:
            # 未指定 dst_rel，按默认 ctype 约定规则推导
            ctype = comp.get("type", "algo")
            if ctype in ("sensor_drv", "driver"):
                src_parts = Path(rel_paths[0]).parts
                if first_src.is_file():
                    category = src_parts[-3] if len(src_parts) >= 3 else "common"
                    component_name = src_parts[-2]
                else:
                    category = src_parts[-2] if len(src_parts) >= 2 else "common"
                    component_name = src_parts[-1]
                dst = custom_root / "driver" / category / component_name
            else:
                component_name = first_src.parent.name if first_src.is_file() else first_src.name
                dst = custom_root / ctype / component_name

        # 标记当前目录为组件叶子节点
        leaf_component_dirs.add(dst)

        # ==============================================================
        # 2. 拷贝源码 (支持单文件 / 多文件 / 目录)
        # ==============================================================
        comp_dirs = set()
        for src_rel in rel_paths:
            src = project_root / src_rel
            if not src.exists():
                print(f"    [warn] src not found: {src_rel}")
                continue

            if src.is_file():
                copy_file(src, dst / src.name, verbose=verbose)
                comp_dirs.add(src.parent)
            else:
                copy_tree(src, dst, exclude_names={"meson.build", "meson.build.example"}, verbose=verbose)
                comp_dirs.add(src)

        # ==============================================================
        # 3. 处理 component 的 meson.build (三级优先级)
        # ==============================================================
        has_example = any((cd / "meson.build.example").exists() for cd in comp_dirs)
        has_orig_meson = any((cd / "meson.build").exists() for cd in comp_dirs)

        if has_example:
            # 优先级 1：如果有专门为 SDK 准备的样例，优先使用
            example_file = next(cd / "meson.build.example" for cd in comp_dirs if (cd / "meson.build.example").exists())
            copy_file(example_file, dst / "meson.build", verbose=verbose)
            print(f"    [meson] copied meson.build.example -> {dst.relative_to(sdk_root)}/meson.build")

        elif has_orig_meson:
            # 优先级 2：如果原开源目录自带 meson.build，直接原样拷贝，不重新生成！
            orig_file = next(cd / "meson.build" for cd in comp_dirs if (cd / "meson.build").exists())
            copy_file(orig_file, dst / "meson.build", verbose=verbose)
            print(f"    [meson] copied original meson.build -> {dst.relative_to(sdk_root)}/meson.build")

        else:
            # 优先级 3：兜底机制，源目录既没有 meson.build 也没有 example 时才自动生成
            generate_clean_component_meson(dst)

        # ==============================================================
        # 4. 拷贝组件预编译库 (如果存在 comp_dir/lib/*.a -> sdk/libs/)
        # ==============================================================
        for cd in comp_dirs:
            comp_lib_dir = cd / "lib"
            if comp_lib_dir.exists():
                for alib in sorted(comp_lib_dir.glob("*.a")):
                    copy_file(alib, sdk_libs_dir / alib.name, verbose=verbose)
                    print(f"    [comp-lib] {cd.relative_to(project_root)}/lib/{alib.name} -> sdk/libs/")

        # ==============================================================
        # 5. 特殊分类处理 (算法同级头文件)
        # ==============================================================
        ctype = comp.get("type", "algo")
        if ctype == "algo":
            for cd in comp_dirs:
                parent_inc = (cd / ".." / "include").resolve()
                if parent_inc.exists():
                    copy_tree(parent_inc, sdk_root / "custom" / "algo" / "include", include_exts={".h"}, verbose=verbose)
                    print(f"    [algo/include] from {parent_inc.relative_to(project_root)}")

        print(f"    {rel_paths} -> {dst.relative_to(sdk_root)}")

    # ------------------------------------------------------------------
    # 6.a 自底向上递归自动生成所有父级容器目录的 meson.build
    # ------------------------------------------------------------------
    generate_container_meson_builds(custom_root, leaf_component_dirs)

    # ------------------------------------------------------------------
    # 7. 根目录文件 + meson.build + tools/ + prebuilts/
    # ------------------------------------------------------------------
    print(f"\n[7] Copying root files & meson.build")
    for rel in ROOT_FILES:
        src = project_root / rel
        if src.exists():
            copy_file(src, sdk_root / src.name, verbose=verbose)
        else:
            print(f"    [warn] not found: {rel}")

    release_meson = project_root / "tools" / "common" / "meson.build"
    if release_meson.exists():
        copy_file(release_meson, sdk_root / "meson.build", verbose=verbose)
        print(f"    meson.build  <- tools/common/meson.build")

    script_name = f"make_{board}_{product}.sh"
    release_shell = project_root / "tools" / "common" / script_name
    if release_shell.exists():
        copy_file(release_shell, sdk_root / release_shell.name, verbose=verbose)
        print(f"    build script  <- {release_shell.relative_to(project_root)}")
    else:
        print(f"    [warn] build script not found: {script_name}")

    src = project_root / TOOLS_SRC
    if src.exists():
        copy_tree(src, sdk_root / "tools", exclude_dirs={"common"}, verbose=verbose)

    src = project_root / PREBUILTS_SRC
    if src.exists():
        copy_tree(src, sdk_root / PREBUILTS_SRC, verbose=verbose)

    # ------------------------------------------------------------------
    print(f"\n{'='*60}")
    print(f"  Done: {sdk_root}")
    print(f"{'='*60}\n")


# ---------------------------------------------------------------------------
# 入口
# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        prog="generate_sdk.py",
        description="Generate SensorHub SDK from a built project",
    )
    parser.add_argument("project_root", nargs="?", default=None,
                        help="Project root (default: ../../ relative to this script)")
    parser.add_argument("--config", default=None,
                        help="Path to sdk_config_*.json")
    parser.add_argument("--verbose", "-v", action="store_true",
                        help="Print every copied file")
    parser.add_argument("--list-configs", action="store_true",
                        help="List available sdk_config_*.json and exit")
    args = parser.parse_args()

    script_dir = Path(__file__).resolve().parent

    if args.list_configs:
        for c in sorted(script_dir.glob("sdk_config_*.json")):
            print(c.name)
        return

    project_root = (
        Path(args.project_root).resolve()
        if args.project_root
        else script_dir.parent.parent.resolve()
    )

    if args.config:
        config_path = Path(args.config).resolve()
    else:
        auto = script_dir / f"sdk_config_{project_root.name}.json"
        config_path = auto if auto.exists() else next(
            iter(sorted(script_dir.glob("sdk_config_*.json"))), None
        )

    if not config_path or not config_path.exists():
        print("[error] no sdk_config_*.json found")
        sys.exit(1)

    print(f"[config] {config_path.name}")
    with open(config_path, encoding="utf-8") as f:
        cfg = json.load(f)

    generate_sdk(project_root, cfg, config_path, verbose=args.verbose)


if __name__ == "__main__":
    main()
