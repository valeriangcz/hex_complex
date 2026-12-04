#从遥操作轨迹中获取没有经过shortcur的分段多项式
#从遥操作轨迹进行shortcut，然后直接构造分段多项式，不进行可行性检查和时间缩短

from datetime import datetime
from pathlib import Path

from hex_se3.runtime import build_hex_state, load_scene_config, scene_path
from hex_se3.se3_post_process import PostProcess, OptCfg


config = load_scene_config("/home/val/BIH_ws/hex_complex/src/hex_se3/config/ship_hull_block.yaml")
path = "/home/val/BIH_ws/hex_complex/src/hex_se3/data/trajectories/ship_hull_teleop_demo_20261204_205618.json"
state,map_config,robot_config = build_hex_state(config)
options = OptCfg()
output_dir = str(scene_path(config, "output_dir"))

post = PostProcess(path, state, options, output_dir=output_dir)

post.ShortCutPath()
post.GetCtrlPoes()
# post.handle_scales={index:1.0 for index in post.short_path_indices}
# post._BuildControlPoses()
post.WriteJson(str(Path(output_dir).expanduser().resolve() / 
                   ("ship_hull_block_fixed_se3_path_{}.json".format(datetime.now().strftime("%Y%m%d_%H%M%S")))),
                   ignore_valid=True)
