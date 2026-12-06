import importlib
import os
from pathlib import Path
import shlex
import sys

try:
    from ament_index_python.packages import PackageNotFoundError
    from ament_index_python.packages import get_package_share_directory
except ImportError:  # pragma: no cover - used only outside ROS environments
    PackageNotFoundError = Exception
    get_package_share_directory = None


PACKAGE_NAME = 'masterarm_pkg'
SOURCE_PACKAGE_ROOT = os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
)


def _candidate_roots():
    roots = []

    if get_package_share_directory is not None:
        try:
            roots.append(get_package_share_directory(PACKAGE_NAME))
        except PackageNotFoundError:
            pass

    roots.append(SOURCE_PACKAGE_ROOT)

    installed_share = os.path.abspath(os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        '..',
        '..',
        'share',
        PACKAGE_NAME,
    ))
    roots.append(installed_share)
    return roots


def resolve_package_file(*relative_parts):
    for root in _candidate_roots():
        candidate = os.path.join(root, *relative_parts)
        if os.path.exists(candidate):
            return candidate

    return os.path.join(_candidate_roots()[0], *relative_parts)


def resolve_source_file(*relative_parts):
    return os.path.join(SOURCE_PACKAGE_ROOT, *relative_parts)


def ensure_pc_environment(entry_file):
    """Load the complete PC overlay before importing shared ROS dependencies.

    Keep this in the existing layout helper so executables symlinked from the
    legacy install prefix can use it without first rebuilding that prefix.
    Re-execution supplies native type support library paths as well as Python
    modules. Call only from executable entries, never while importing a library.
    """
    try:
        for module in ('teleop_core.control', 'teleop_interfaces.msg',
                       'teleop_interfaces.srv', 'rclpy'):
            importlib.import_module(module)
        getattr(importlib.import_module('teleop_interfaces.msg'), 'TeleopAgentStatus')
        getattr(importlib.import_module('teleop_interfaces.srv'), 'ControlTeleopAgent')
        return
    except (ImportError, AttributeError) as exc:
        missing = str(exc)

    entry = Path(entry_file).resolve()
    workspace = next((parent for parent in entry.parents
                      if (parent/'src/masterarm_pkg/package.xml').is_file()), None)
    setup = workspace/'install_pc/setup.bash' if workspace else None
    marker = '_MASTERARM_PC_ENV_LOADED'
    if setup is not None and setup.is_file() and not os.environ.get(marker):
        print(f'加载 PC ROS 环境：{setup}', file=sys.stderr, flush=True)
        env = os.environ.copy()
        env[marker] = '1'
        os.execvpe('bash', ['bash', '--noprofile', '--norc', '-c',
                          'source "$1" && shift && exec "$@"',
                          'masterarm-startup', str(setup), sys.executable,
                          str(entry), *sys.argv[1:]], env)

    root = workspace.parent if workspace else Path('~/master_arm').expanduser()
    print(f'主臂启动依赖不可用：{missing}\n'
          '请先构建 PC 包，再在启动终端加载环境：\n'
          f'  cd {shlex.quote(str(root))}\n'
          '  ./tools/dev.sh build pc --cmake-args -DBUILD_TESTING=OFF\n'
          '  source /opt/ros/humble/setup.bash\n'
          '  source ros2_ws/install_pc/setup.bash\n'
          f'  python3 {shlex.quote(str(entry))}\n', file=sys.stderr)
    raise SystemExit(1)
