"""bringup.launch.py：兼容入口，直接委托给 dogdingwei.launch.py。"""

from pathlib import Path
import importlib.util

_spec = importlib.util.spec_from_file_location(
    'dogdingwei_launch', Path(__file__).resolve().with_name('dogdingwei.launch.py')
)
_module = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_module)

generate_launch_description = _module.generate_launch_description
