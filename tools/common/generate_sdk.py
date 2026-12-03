#!/usr/bin/env python3
"""
generate_sdk.py — SensorHub SDK 打包脚本 (支持单配置精细过滤与多配置全量打包)

用法:
  python3 generate_sdk.py [project_root] [--config sdk_config_xxx.json] [-v]

核心架构设计:
  1. 物理仓全量平铺: sdk/objs/ 与 sdk/libs/ 保持单层平铺，存放预编译二进制，杜绝体积冗余。
  2. 逻辑清单目标隔离: 在 sdk/<board>/<product>/ 下生成专属 meson.build，引用物理仓并主动
     剔除该 Target 对应的 opensource 源码与二进制，由 SDK 根目录按需动态加载。
  3. 开源源码产品隔离: 统一收拢到 custom/<board>/<product>/ 下，配合动态 subdir 路由，
     防止不同产品线之间产生源码编译冲突。

主执行流程 (流水线机制):
  1. [Target 循环] 针对每个 target 处理配置与开源源码:
     a) 拷贝 config/<board>/<product>/ 目录
     b) 拷贝开源组件源码至 custom/<board>/<product>/ 下 (支持单文件/多文件/目录, dst_rel 优先)
     c) 处理组件 meson.build (三级优先级: .example 优先 > 原生保留 > 自动重构生成)
     d) 收集各 Target 的元数据 (board/product/build_dir/开源组件)，推迟生成清单
  2. [容器构建] 自底向上递归生成 custom/ 下各父级容器目录的 meson.build。
  3. [单次搜集] .o 对象文件 -> sdk/objs/ (物理平铺，排除 version、config 及开源 .o)。
  4. [单次搜集] .a 静态库 -> sdk/libs/ (物理平铺四路收集):
     a) sasos/<board>/libsasos.a (按唯一 board 去重)
     b) build_dir 下编译产物 lib*.a
     c) 全使能搜集 sensor_drv/ 下的驱动静态库
     d) libsensoralg/ 预编译 ROM 库及 custom 启用的组件库
     * 多配置模式全量搜集库；单配置模式按开源列表过滤跳过。
  5. [清单生成] 遍历元数据，生成各个 Target 专属的 sdk/<board>/<product>/meson.build
     链接清单 (精准绑定非开源的 .o 与 .a 列表)。
  6. [单次拷贝] sdk/include/ 按固定规则拷贝头文件 (保留所有 .h, 确保闭源产品编译不缺声明)。
  7. [单次拷贝] 根目录构建文件 + tools/ + 各 Target 对应的 make_<board>_<product>.sh 脚本。
"""

import re
import sys
import glob
import json
import shutil
import argparse
from pathlib import Path
import hashlib
import subprocess

# ---------------------------------------------------------------------------
# CONFIG_ -> sensor_drv 子目录  （脚本内置，不出现在 json）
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
SUBDIR_EXCLUDES = {"test"}

# 固定拷贝到 sdk release 根目录的文件（相对 project_root）
ROOT_FILES = [
    "sensorhub.lds",
    "riscv-none-elf.txt",
    "version.c.in",
    "board_config.h",
    "build.json",
    "Makefile"
]

TOOLS_SRC = "tools"
PREBUILTS_SRC = "prebuilts"
VERSION_OBJ_PATTERN = re.compile(r".*version\.c\.o$")


def find_build_script(project_root: Path, target: dict, board: str, product: str) -> Path | None:
    """
    查找当前 Target 对应的编译脚本:
    1. 优先使用 target 中显式指定的 "build_script"
    2. 依次按规则推导候选文件:
       - shell/{board}_{product}.sh (如 shell/watchone_epicaigo.sh)
       - shell/{board}_{product_without_evb}.sh
       - shell/{board}_{product_without_watch}.sh
       - tools/common/make_{board}_{product}.sh
    """
    # 1. JSON 中显式配置
    if target.get("build_script"):
        sh_path = project_root / target["build_script"]
        if sh_path.exists():
            return sh_path

    # 2. 规则推导候选列表
    candidates = [
        project_root / "shell" / f"{board}_{product}.sh",
        project_root / "shell" / f"{board}_{product.removesuffix('_evb')}.sh",
        project_root / "shell" / f"{board}_{product.removesuffix('_watch')}.sh",
        project_root / "tools" / "common" / f"make_{board}_{product}.sh",
    ]

    for cand in candidates:
        if cand.exists():
            return cand
    return None


def run_build_script(build_sh: Path, project_root: Path) -> bool:
    """运行编译脚本并等待完成"""
    print(f"\n  [auto-build] Running: bash {build_sh.relative_to(project_root)} ...")
    try:
        # 使用 bash 运行，工作目录为 project_root，标准输出直接流向终端显示进度
        ret = subprocess.run(
            ["bash", str(build_sh)],
            cwd=str(project_root),
            check=True
        )
        return ret.returncode == 0
    except subprocess.CalledProcessError as e:
        print(f"  [error] Build script failed with exit code: {e.returncode}")
        return False
    except Exception as e:
        print(f"  [error] Failed to execute build script: {e}")
        return False


# ---------------------------------------------------------------------------
# config.mak 解析与辅助工具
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
# 库与对象搜集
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


# ---------------------------------------------------------------------------
# 文件工具与 Meson 生成辅助函数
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

            if p.is_file():
                if p.suffix in src_exts:
                    rel_posix = p.relative_to(project_root).as_posix()
                    obj_name = rel_posix.replace("/", "_") + ".o"
                    opensource_objs.add(obj_name)
            elif p.is_dir():
                for src_file in p.rglob("*"):
                    if src_file.is_file() and src_file.suffix in src_exts:
                        rel_posix = src_file.relative_to(project_root).as_posix()
                        obj_name = rel_posix.replace("/", "_") + ".o"
                        opensource_objs.add(obj_name)

    return opensource_objs


def get_lib_clean_name(a_path: Path) -> str:
    """从 libfoo_bar.a 中提取库名 foo_bar 用于 c.find_library"""
    name = a_path.name
    if name.startswith("lib") and name.endswith(".a"):
        return name[3:-2]
    if name.endswith(".a"):
        return name[:-2]
    return name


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


def generate_container_meson_builds(custom_root: Path, s_leaf_component_dirs: set[Path]):
    """自底向上递归为 custom/ 下每个深层 Target 容器目录生成 meson.build"""
    if not custom_root.exists():
        return

    # 收集 custom/ 下的所有子目录，并按路径深度从深到浅排序
    all_dirs = sorted(
        [d for d in custom_root.rglob("*") if d.is_dir()] + [custom_root],
        key=lambda p: len(p.parts),
        reverse=True
    )

    for d in all_dirs:
        if d in s_leaf_component_dirs:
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


def compute_file_hash(path: Path) -> str:
    """计算文件的 SHA256 哈希值"""
    h = hashlib.sha256()
    with open(path, "rb") as f:
        while chunk := f.read(65536):
            h.update(chunk)
    return h.hexdigest()


def compare_and_classify_artifacts(
    target_artifacts_map: dict[str, dict[str, Path]]
) -> tuple[dict[str, Path], dict[str, dict[str, Path]]]:
    """
    【通用比对接口】：同时适用于 .o 目标文件和 .a 静态库
    通过 SHA256 哈希比对判断文件是否在所有目标中均存在且内容完全一致。
      - 一致 -> 归入公共池 (common_artifacts -> sdk/objs/ 或 sdk/libs/)
      - 有差异或独有 -> 归入各端点私有沙箱 (diff_artifacts -> sdk/<board>/<product>/...)
    """
    total_targets = len(target_artifacts_map)
    common_artifacts: dict[str, Path] = {}
    diff_artifacts_per_target: dict[str, dict[str, Path]] = {k: {} for k in target_artifacts_map}

    # 单配置模式下，全部直接进入公共池，不建私有沙箱
    if total_targets <= 1:
        for t_key, items in target_artifacts_map.items():
            common_artifacts.update(items)
        return common_artifacts, diff_artifacts_per_target

    all_names = set()
    for items in target_artifacts_map.values():
        all_names.update(items.keys())

    for item_name in sorted(all_names):
        present_targets = [t for t, items in target_artifacts_map.items() if item_name in items]

        if len(present_targets) == total_targets:
            first_path = target_artifacts_map[present_targets[0]][item_name]
            first_hash = compute_file_hash(first_path)

            if all(compute_file_hash(target_artifacts_map[t][item_name]) == first_hash for t in present_targets[1:]):
                common_artifacts[item_name] = first_path
                continue

        for t in present_targets:
            diff_artifacts_per_target[t][item_name] = target_artifacts_map[t][item_name]

    return common_artifacts, diff_artifacts_per_target


def copy_lib_artifact(lib_path: Path, dst_dir: Path, verbose: bool = False):
    """
    拷贝 .a 静态库；若同级存在 Meson 生成的 thin archive 伴随目录 (*.a.p)，一并递归拷贝。
    """
    ensure_dir(dst_dir)
    # 1. 拷贝 .a 库索引文件
    copy_file(lib_path, dst_dir / lib_path.name, verbose=verbose)

    # 2. 检测并同步拷贝 thin archive 依赖的 *.a.p 目录
    accompany_p_dir = lib_path.parent / f"{lib_path.name}.p"
    if accompany_p_dir.is_dir():
        copy_tree(accompany_p_dir, dst_dir / accompany_p_dir.name, verbose=verbose)
        if verbose:
            print(f"    [thin-archive] copied {accompany_p_dir.name} -> {dst_dir.name}/")


# ---------------------------------------------------------------------------
# 主流程
# ---------------------------------------------------------------------------

def generate_sdk(project_root: Path, cfg: dict, config_path: Path, verbose: bool = False):
    # 归一化处理：兼容单配置与多配置 JSON
    is_multi_config = "configs" in cfg and isinstance(cfg["configs"], list)

    if is_multi_config:
        target_configs = cfg["configs"]
        sdk_target_rel = cfg.get("sdk_target_path", "out/sdk_release")
        mode_str = "Multi-Config"
    else:
        target_configs = [cfg]
        sdk_target_rel = cfg.get("sdk_target_path", "out/sdk_release")
        mode_str = "Single-Config"

    # 根目录全局 build_dir（作为缺省回退值）
    root_build_rel = cfg.get("build_dir")

    sdk_root = project_root / sdk_target_rel
    sdk_sdk_dir = sdk_root / "sdk"
    sdk_objs_dir = sdk_sdk_dir / "objs"    # 保持原样的公共 .o 目录
    sdk_libs_dir = sdk_sdk_dir / "libs"    # 保持原样的公共 .a 目录
    sdk_inc_dir  = sdk_sdk_dir / "include"

    print(f"\n{'='*60}")
    print(f"  Generating SDK ({mode_str} Mode)")
    print(f"  project root : {project_root}")
    print(f"  sdk output   : {sdk_root}")
    print(f"  targets      : {len(target_configs)} configuration(s)")
    print(f"{'='*60}\n")

    # 清除旧的 sdk 目录
    if sdk_root.exists():
        print(f"[clean] Removing existing sdk: {sdk_root}")
        shutil.rmtree(sdk_root)
    sdk_root.mkdir(parents=True)

    ensure_dir(sdk_libs_dir)
    ensure_dir(sdk_objs_dir)

    s_leaf_component_dirs: set[Path] = set()
    s_opensource_comps: list[dict] = []
    s_target_records: list[dict] = []

    # 用于收集各 Target 候选文件的内存字典
    target_objs_candidates: dict[str, dict[str, Path]] = {}
    target_libs_candidates: dict[str, dict[str, Path]] = {}

    # ------------------------------------------------------------------
    # 0. 检查顶层 meson.build
    # ------------------------------------------------------------------
    meson_build = project_root / "meson.build"
    subdirs = extract_subdirs(meson_build, SUBDIR_EXCLUDES)
    print(f"[0] meson.build subdirs (excl. test/sasos): {subdirs}")

    # ------------------------------------------------------------------
    # 步骤 1: [循环处理] 拷贝各 target 的 config/ 与 custom/ 源码，收集候选 .o 与 .a
    # ------------------------------------------------------------------
    print(f"\n[1] Copying Target Configurations & Custom Opensource Sources")
    for idx, target in enumerate(target_configs, 1):
        board   = target.get("board", "WATCHONE").lower()
        product = target.get("custom_product", "ASRMICRO_EVB").lower()
        target_key = f"{board}_{product}"

        # 需求实现：优先使用 target["build_dir"]，不存在则沿用根目录的 build_dir
        target_build_rel = target.get("build_dir") or root_build_rel
        if not target_build_rel:
            print(f"[error] No build_dir specified for target {board.upper()}_{product.upper()} and no global build_dir in root cfg.")
            sys.exit(1)

        build_dir = project_root / target_build_rel
        elf_p_dir = build_dir / "sensorhub.elf.p"

        print(f"\n  >>> Target [{idx}/{len(target_configs)}]: BOARD={board.upper()}, PRODUCT={product.upper()}")
        print(f"      build_dir: {build_dir}")

        # 检查构建产物是否存在；若不存在，尝试自动寻找脚本执行编译并等待完成
        if not build_dir.exists() or not elf_p_dir.exists():
            print(f"      [info] Build outputs not found for {board.upper()}_{product.upper()}, attempting to auto-build...")
            build_sh = find_build_script(project_root, target, board, product)

            if build_sh:
                success = run_build_script(build_sh, project_root)
                if not success:
                    print(f"[error] Auto-build failed for {board.upper()}_{product.upper()}. Aborting.")
                    sys.exit(1)
            else:
                print(f"[error] Build output not found and no matching build script in shell/ or tools/common/!")
                print(f"        Expected build_dir: {build_dir}")
                print(f"        Expected script   : shell/{board}_{product}.sh")
                sys.exit(1)

        # 编译完成后再次确认产物是否存在
        if not build_dir.exists():
            print(f"[error] build_dir still not found after build: {build_dir}")
            sys.exit(1)

        if not elf_p_dir.exists():
            print(f"[error] sensorhub.elf.p still not found after build: {elf_p_dir}")
            sys.exit(1)

        # 1a. 拷贝 config/<board>/<product>/ 对应目录
        config_rel = f"config/{board}/{product}"
        config_src = project_root / config_rel
        config_dst = sdk_root / config_rel
        print(f"      Copying {config_rel}/ -> config/")
        copy_tree(config_src, config_dst, verbose=verbose)

        # 1b. 隔离处理开源组件源码 (放置在 custom/<board>/<product>/ 下)
        opensource_comps = [c for c in target.get("opensource_components", []) if c.get("src_rel")]
        has_opensource = bool(opensource_comps)
        print(f"      opensource_components: {len(opensource_comps)}{'' if has_opensource else ' (none)'}")
        custom_root = sdk_root / "custom" / f"{board}/{product}"
        if has_opensource:
            ensure_dir(custom_root)
        s_opensource_comps.extend(opensource_comps)

        for comp in opensource_comps:
            rel_paths = get_src_rel_paths(comp)
            if not rel_paths:
                continue

            first_src = project_root / rel_paths[0]

            if comp.get("dst_rel"):
                dst_rel_clean = comp["dst_rel"].strip("/")
                dst = custom_root / dst_rel_clean
            else:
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

            s_leaf_component_dirs.add(dst)

            # 拷贝源码 (支持单文件 / 多文件 / 目录)
            comp_dirs = set()
            for src_rel in rel_paths:
                src = project_root / src_rel
                if not src.exists():
                    print(f"      [warn] src not found: {src_rel}")
                    continue

                if src.is_file():
                    copy_file(src, dst / src.name, verbose=verbose)
                    comp_dirs.add(src.parent)
                else:
                    copy_tree(src, dst, exclude_names={"meson.build", "meson.build.example"}, verbose=verbose)
                    comp_dirs.add(src)

            # 三级优先级处理 component meson.build (防止误抓根目录 meson.build)
            valid_comp_dirs = {cd for cd in comp_dirs if cd != project_root}
            is_pure_dir_comp = any((project_root / r).is_dir() for r in rel_paths)
            has_example = any((cd / "meson.build.example").exists() for cd in valid_comp_dirs)
            has_orig_meson = any((cd / "meson.build").exists() for cd in valid_comp_dirs)

            if is_pure_dir_comp and has_example:
                example_file = next(cd / "meson.build.example" for cd in valid_comp_dirs if (cd / "meson.build.example").exists())
                copy_file(example_file, dst / "meson.build", verbose=verbose)
                print(f"      [meson] copied meson.build.example -> {dst.relative_to(sdk_root)}/meson.build")
            elif is_pure_dir_comp and has_orig_meson:
                orig_file = next(cd / "meson.build" for cd in valid_comp_dirs if (cd / "meson.build").exists())
                copy_file(orig_file, dst / "meson.build", verbose=verbose)
                print(f"      [meson] copied original meson.build -> {dst.relative_to(sdk_root)}/meson.build")
            else:
                generate_clean_component_meson(dst)

            # 复制三方预编译库 (支持伴随的 thin archive 目录 *.a.p)
            for cd in comp_dirs:
                comp_lib_dir = cd / "lib"
                if comp_lib_dir.exists():
                    for alib in sorted(comp_lib_dir.glob("*.a")):
                        copy_lib_artifact(alib, sdk_libs_dir, verbose=verbose)

            # 算法同级头文件特殊处理
            ctype = comp.get("type", "algo")
            if ctype == "algo":
                for cd in comp_dirs:
                    parent_inc = (cd / ".." / "include").resolve()
                    if parent_inc.exists():
                        copy_tree(parent_inc, custom_root / "algo" / "include", include_exts={".h"}, verbose=verbose)

        # 1c. 搜集该 Target 的候选 .o 列表 (排除开源 .o 与 config .o)
        target_opensource_obj_set = get_opensource_obj_set(project_root, opensource_comps)
        config_obj_set = get_opensource_obj_set(project_root, [{"src_rel": "config"}])
        target_objs_candidates[target_key] = {}

        if elf_p_dir.exists():
            for obj in sorted(elf_p_dir.glob("*.o")):
                if VERSION_OBJ_PATTERN.match(obj.name):
                    continue
                if obj.name in config_obj_set or obj.name in target_opensource_obj_set:
                    continue
                target_objs_candidates[target_key][obj.name] = obj

        # 1d. 搜集该 Target 的候选 .a 静态库列表
        target_opensource_src_rels = [src_rel for c in opensource_comps for src_rel in get_src_rel_paths(c)]
        mak_dict = parse_config_mak(project_root / f"config/{board}/{product}" / "config.mak")
        enabled = enabled_configs(mak_dict)
        target_libs_candidates[target_key] = {}

        sasos_lib = project_root / "sasos" / board / "libsasos.a"
        if sasos_lib.exists():
            target_libs_candidates[target_key][get_lib_clean_name(sasos_lib)] = sasos_lib

        for p in collect_build_libs(build_dir, target_opensource_src_rels):
            if p.is_file():
                target_libs_candidates[target_key][get_lib_clean_name(p)] = p

        for p in collect_drv_libs(project_root, enabled, target_opensource_src_rels):
            target_libs_candidates[target_key][get_lib_clean_name(p)] = p

        for p in collect_libsensoralg_libs(project_root, build_dir, board, enabled, target_opensource_src_rels):
            target_libs_candidates[target_key][get_lib_clean_name(p)] = p

        # 暂存 Target 元数据
        s_target_records.append({
            "board": board,
            "product": product,
            "target_key": target_key,
            "build_dir": build_dir,
            "elf_p_dir": elf_p_dir,
            "opensource_comps": opensource_comps,
        })

    # ------------------------------------------------------------------
    # 步骤 2: [比对与分发] .o 对象文件 (相同放 sdk/objs/，差异放端点沙箱)
    # ------------------------------------------------------------------
    print(f"\n[2] Comparing & distributing .o objects across targets...")
    common_objs, diff_objs_per_target = compare_and_classify_artifacts(target_objs_candidates)
    print(f"    Common .o (in sdk/objs/): {len(common_objs)}")

    # 拷贝公共 .o 到公共仓 sdk/objs/
    if common_objs:
        ensure_dir(sdk_objs_dir)
        for o_name, o_path in common_objs.items():
            copy_file(o_path, sdk_objs_dir / o_name, verbose=verbose)

    # ------------------------------------------------------------------
    # 步骤 3: [比对与分发] .a 静态库 (相同放 sdk/libs/，差异放端点沙箱，支持 thin archive)
    # ------------------------------------------------------------------
    print(f"\n[3] Comparing & distributing .a libraries across targets...")
    common_libs, diff_libs_per_target = compare_and_classify_artifacts(target_libs_candidates)
    print(f"    Common .a (in sdk/libs/): {list(common_libs.keys())}")

    # 拷贝公共 .a 到公共仓 sdk/libs/ (自动同步拷贝 *.a.p 目录)
    if common_libs:
        ensure_dir(sdk_libs_dir)
        for lib_name, lib_path in common_libs.items():
            copy_lib_artifact(lib_path, sdk_libs_dir, verbose=verbose)

    # ------------------------------------------------------------------
    # 步骤 3.1: 拷贝各 Target 私有差异文件并生成 sdk/<board>/<product>/meson.build 清单
    # ------------------------------------------------------------------
    print(f"\n[3.1] Generating target manifests & distributing differential binaries")
    for rec in s_target_records:
        board = rec["board"]
        product = rec["product"]
        target_key = rec["target_key"]

        # 端点专属目录：sdk/<board>/<product>/
        target_sdk_dir  = sdk_sdk_dir / board / product
        target_objs_dir = target_sdk_dir / "objs"
        target_libs_dir = target_sdk_dir / "libs"
        ensure_dir(target_sdk_dir)

        # 3.1a 拷贝端点专属差异化 .o (如有)
        target_diff_objs = diff_objs_per_target.get(target_key, {})
        if target_diff_objs:
            ensure_dir(target_objs_dir)
            for o_name, o_path in target_diff_objs.items():
                copy_file(o_path, target_objs_dir / o_name, verbose=verbose)

        # 3.1b 拷贝端点专属差异化 .a (如有，自动同步拷贝 *.a.p 目录)
        target_diff_libs = diff_libs_per_target.get(target_key, {})
        if target_diff_libs:
            ensure_dir(target_libs_dir)
            for lib_name, lib_path in target_diff_libs.items():
                copy_lib_artifact(lib_path, target_libs_dir, verbose=verbose)

        # 3.1c 生成该 Target 专属的 sdk/<board>/<product>/meson.build 清单
        manifest_lines = [f"# Auto-generated manifest for {board}/{product}\n"]

        # 1) 关联公共 .o (来自 sdk/objs/)
        target_all_objs = target_objs_candidates.get(target_key, {})
        needed_common_objs = [o for o in target_all_objs if o in common_objs]
        if needed_common_objs:
            objs_list_str = ",\n  ".join(f"'../../objs/{o}'" for o in sorted(needed_common_objs))
            manifest_lines.append(f"sdk_objs += files(\n  {objs_list_str}\n)\n\n")

        # 2) 关联私有差异 .o (来自本地 objs/)
        if target_diff_objs:
            diff_objs_str = ",\n  ".join(f"'objs/{o}'" for o in sorted(target_diff_objs.keys()))
            manifest_lines.append(f"sdk_objs += files(\n  {diff_objs_str}\n)\n\n")

        # 3) 关联公共静态库 (来自 sdk/libs/)
        target_all_libs = target_libs_candidates.get(target_key, {})
        needed_common_libs = [l for l in target_all_libs if l in common_libs]
        if needed_common_libs:
            manifest_lines.append("global_lib_dir = meson.current_source_dir() / '../../libs'\n")
            common_list_str = ", ".join(f"'{l}'" for l in sorted(needed_common_libs))
            manifest_lines.append(f"foreach l : [{common_list_str}]\n  combined_dependencies += c.find_library(l, dirs: global_lib_dir)\nendforeach\n\n")

        # 4) 关联私有差异静态库 (来自本地 libs/)
        if target_diff_libs:
            manifest_lines.append("local_lib_dir = meson.current_source_dir() / 'libs'\n")
            diff_list_str = ", ".join(f"'{l}'" for l in sorted(target_diff_libs.keys()))
            manifest_lines.append(f"foreach l : [{diff_list_str}]\n  combined_dependencies += c.find_library(l, dirs: local_lib_dir)\nendforeach\n\n")

        (target_sdk_dir / "meson.build").write_text("".join(manifest_lines), encoding="utf-8")
        print(f"    generated manifest: sdk/{board}/{product}/meson.build (common_objs={len(needed_common_objs)}, diff_objs={len(target_diff_objs)}, common_libs={len(needed_common_libs)}, diff_libs={len(target_diff_libs)})")

    # ------------------------------------------------------------------
    # 步骤 4: [单次拷贝] 头文件 -> sdk/include/ (完整保留所有 .h)
    # ------------------------------------------------------------------
    print(f"\n[4] Copying headers -> sdk/include/")
    opensource_dir_rels = []
    for c in s_opensource_comps:
        for src_rel in get_src_rel_paths(c):
            p = project_root / src_rel
            if p.is_dir():
                opensource_dir_rels.append(src_rel)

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
    # 步骤 5: [单次拷贝] 根目录构建文件、tools/ 与 Shell 构建脚本
    # ------------------------------------------------------------------
    print(f"\n[5] Copying root files & tools/")
    # config_meson = project_root / "config" / "meson.build"
    # if config_meson.exists():
    #     copy_file(config_meson, sdk_root / "config" / "meson.build", verbose=verbose)
    copy_tree(project_root / "config", sdk_root / "config", max_depth=1, verbose=verbose)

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

    # 拷贝各个 Target 对应的构建 Shell 脚本
    for target in target_configs:
        board   = target.get("board", "WATCHONE").lower()
        product = target.get("custom_product", "ASRMICRO_EVB").lower()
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
    # 步骤 6: 自底向上递归自动生成 custom/ 下各级容器目录的 meson.build
    # ------------------------------------------------------------------
    for target in target_configs:
        board   = target.get("board", "WATCHONE").lower()
        product = target.get("custom_product", "ASRMICRO_EVB").lower()
        target_custom_root = sdk_root / "custom" / f"{board}/{product}"
        if target_custom_root.exists():
            print(f"\n[6] Generating container meson.builds in {target_custom_root.relative_to(sdk_root)}")
            generate_container_meson_builds(target_custom_root, s_leaf_component_dirs)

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
        description="Generate SensorHub SDK from built project(s)",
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
