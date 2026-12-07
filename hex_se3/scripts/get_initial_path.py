#从遥操作轨迹中获取没有经过shortcur的分段多项式
#从遥操作轨迹进行shortcut，然后直接构造分段多项式，不进行可行性检查和时间缩短

from datetime import datetime
from pathlib import Path

from hex_se3.runtime import build_hex_state, load_scene_config, scene_path
from hex_se3.se3_post_process import PostProcess, OptCfg


config = load_scene_config("/root/workspace/hex_complex/src/hex_se3/config/two_walls.yaml")
path = "/root/workspace/hex_complex/src/hex_se3/data/trajectories/two_walls_teleop_demo_20261207_071847.json"
state,map_config,robot_config = build_hex_state(config)
options = OptCfg()
output_dir = str(scene_path(config, "output_dir"))

post = PostProcess(
    path, state, options, output_dir=output_dir,
    branches_index=config["branches_index"],
)

post.ShortCutPath()
post.GetCtrlPoes()
# post.handle_scales={index:1.0 for index in post.short_path_indices}
# post._BuildControlPoses()
post.WriteJson(str(Path(output_dir).expanduser().resolve() / 
                   ("two_walls_fixed_se3_path_{}.json".format(datetime.now().strftime("%Y%m%d_%H%M%S")))),
                   ignore_valid=True)
