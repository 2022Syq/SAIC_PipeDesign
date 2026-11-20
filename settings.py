
from pathlib import Path

PROJECT_DIR = Path(__file__).resolve().parent
OUTPUT_DIR = PROJECT_DIR / "outputs"

# Input CAD files
BASE_STEP_DIR = PROJECT_DIR / "base"
# 用户上传的 CATIA Part 文件目录；upload.py 会把其中的 Part 文件转换为 IGES 后放入 base。
UPLOAD_DIR = PROJECT_DIR / "upload"
"""
# Pipe endpoints and tangent reference points, in mm.
# Desired travel directions are:
#   START_DIR_POINT - START
#   GOAL_DIR_POINT - GOAL
START = [667.89992539, -677.49999999, -123.04919729]
GOAL = [3467.9829, -5.33132836e-06, -49.9114771]
START_DIR_POINT = [677.89992539, -677.49999999, -123.04919729]
GOAL_DIR_POINT = [3487.3493454673044, -5.334146565711675e-06, -34.101965995796895]
"""
# 本轮从 CATIA 的 Point 几何图形集实测，坐标单位为 mm。
START = [342.451906832948, 12.999670898326, 440.225225415403]
GOAL = [822.396271951046, 90.892893971291, 136.0299825696]
START_DIR_POINT = [372.451906832911, 12.999670413963, 440.225178540611]
GOAL_DIR_POINT = [852.379284693419, 90.892893826521, 137.039411562012]

# Hanger mounting points measured from CATIA. main_point.py searches GUADIAN,
# GUADIAN1 ... GUADIAN10 and writes all found points here.
HANGER_POINTS = []
# A valid pipe route should pass within this distance of each hanger point (mm).
HANGER_POINT_DISTANCE_RANGE = 100.0

# 空调管规格。按生成组件分段计量；胶管和铝套区间不额外计入金属管（v2.4 Q25）。
# SAAA 表中的 R15、R20 等表示最低中心线弯曲半径，实际半径允许等于或大于该值。
# 金属弯管半径采用 SAAA 表值作为最低值；不叠加 1.5D。
# 直线段推荐值和极限值分别按 SAAA F2:F5 执行；F1 的 1.5D 是模具夹痕说明，不替代各规格极限值。
# 金属和胶管半径均不得低于对应规格表值；胶管最小弯曲半径按 SAAA 原表执行。
# recommended_bend_radius 仅提供搜索参考值，使用时会提升到至少 minimum_bend_radius；
# 它不是最终固定值或上限。最终半径由直线余量、端点切向、挂点和净空共同确定，
# 同一路线统一使用选中的实际半径，例如 metal_9 的最低 R15 可采用 R22。
ACTIVE_PIPE_SPEC = "metal_19_05"
PIPE_SPECS = {
    "metal_9": {
        "kind": "metal",
        "material": "3003 H14",
        "outer_diameter": 9.0,
        "inner_diameter": 6.5,
        "wall_thickness": 1.25,
        "flexibility": "rigid",
        "recommended_bend_radius": 15.0,
        "minimum_bend_radius": 15.0,
        "straight_recommended": 13.5,
        "straight_minimum": 9.0,
    },
    "metal_12": {
        "kind": "metal",
        "material": "3003 H14",
        "outer_diameter": 12.0,
        "inner_diameter": 8.8,
        "wall_thickness": 1.6,
        "flexibility": "rigid",
        "recommended_bend_radius": 20.0,
        "minimum_bend_radius": 20.0,
        "straight_recommended": 18.0,
        "straight_minimum": 12.0,
    },
    "metal_16": {
        "kind": "metal",
        "material": "3003 H14",
        "outer_diameter": 16.0,
        "inner_diameter": 12.8,
        "wall_thickness": 1.6,
        "flexibility": "rigid",
        "recommended_bend_radius": 25.0,
        "minimum_bend_radius": 25.0,
        "straight_recommended": 20.0,
        "straight_minimum": 16.0,
    },
    "metal_19_05": {
        "kind": "metal",
        "material": "3103 H112",
        "outer_diameter": 19.05,
        "inner_diameter": 16.05,
        "wall_thickness": 1.5,
        "flexibility": "rigid",
        "recommended_bend_radius": 27.5,
        "minimum_bend_radius": 27.5,
        "straight_recommended": 25.0,
        "straight_minimum": 20.0,
    },
    "hose_8DE3": {
        "kind": "hose",
        "material": "8DE3",
        "outer_diameter": 15.0,
        "inner_diameter": 8.4,
        "wall_thickness": 3.3,
        "flexibility": "flexible",
        # v3: these are the strict 3D boundary, not an inclusive minimum.
        # Runtime overrides always recompute it from the actual outer diameter.
        "recommended_bend_radius": 45.0,
        "minimum_bend_radius": 45.0,
        "straight_recommended": None,
        "straight_minimum": None,
        "aluminum_sleeve_back_recommended": 20.0,
        "aluminum_sleeve_back_minimum": 15.0,
    },
    "hose_11DE3": {
        "kind": "hose",
        "material": "11DE3",
        "outer_diameter": 19.0,
        "inner_diameter": 11.9,
        "wall_thickness": 3.55,
        "flexibility": "flexible",
        "recommended_bend_radius": 57.0,
        "minimum_bend_radius": 57.0,
        "straight_recommended": None,
        "straight_minimum": None,
        "aluminum_sleeve_back_recommended": 20.0,
        "aluminum_sleeve_back_minimum": 12.0,
    },
    "hose_15DE3": {
        "kind": "hose",
        "material": "15DE3",
        "outer_diameter": 24.0,
        "inner_diameter": 15.9,
        "wall_thickness": 4.05,
        "flexibility": "flexible",
        "recommended_bend_radius": 72.0,
        "minimum_bend_radius": 72.0,
        "straight_recommended": None,
        "straight_minimum": None,
        "aluminum_sleeve_back_recommended": 20.0,
        "aluminum_sleeve_back_minimum": 16.0,
    },
}

# 胶管分段参数（单位：mm）。PIPE_SEGMENTS 为空时保持历史整根铝管行为。
# min_length_mm 不得低于 100 mm；hose_length_mm 可在不低于
# 该下限时调整。position_s_mm 是胶管中心沿整条中心线的弧长位置，省略时取中部。
HOSE_LENGTH_OPTIONS_MM = (100.0,)
DEFAULT_HOSE_LENGTH_MM = 100.0
HOSE_SLACK_RECOMMENDED_MM = 35.0
DEFAULT_ALUMINUM_SLEEVE_LENGTH_MM = 30.0
DEFAULT_SLEEVE_RADIAL_CLEARANCE_MM = 0.0
ENGINEERING_COMPONENT_COLORS = {
    "aluminum": "#c7b79d",  # CATIA 中相近的浅铝色
    "hose": "#b24f45",      # 红褐色胶管
    "sleeve": "#c5a12a",    # 土黄色铝套
}

# 每个条目表示一个“铝套 + 胶管 + 铝套”局部替换段，位置沿规划路线弧长指定。
# 例：{"core_spec":"metal_9", "cover_spec":"hose_8DE3",
#      "min_length_mm":30.0, "sleeve_length_mm":30.0}
# 省略 position_s_mm/position_ratio 时取路线中部；空表时保持整根铝管。
PIPE_SEGMENTS = []

# 已确认的空调管通用工艺规则。
BEND_ANGLE_RECOMMENDED_DEG = 10.0
BEND_ANGLE_MINIMUM_DEG = 5.0
WELD_SPACING_RECOMMENDED = 30.0
WELD_SPACING_MINIMUM = 25.0
VALVE_STRAIGHT_RECOMMENDED = 25.0
VALVE_STRAIGHT_MINIMUM = 5.0
ALUMINUM_SLEEVE_AXIS_CLEARANCE_RECOMMENDED = 80.0
ALUMINUM_SLEEVE_AXIS_CLEARANCE_MINIMUM = 65.0
ALUMINUM_SLEEVE_BACK_LENGTHS = {
    "hose_8DE3": (20.0, 15.0),
    "hose_11DE3": (20.0, 12.0),
    "hose_15DE3": (20.0, 16.0),
    "metal_19_05": (30.0, 25.0),
}

# 连接件只记录型号，当前不参与路线约束。
CONNECTOR_CATALOG = (
    "SKC-9AA", "SKC-9AC", "SKC-12AA", "SKC-16AA",
    "SKC-16AC", "SKC-19AF", "SKC-19AB",
)

# 工程师确认 CAD 对应关系后填写；空表不会凭空推断工艺件位置。
WELD_POINTS = []
VALVE_SEATS = []
ALUMINUM_SLEEVES = []

# 规划阶段使用当前测试路线的最大包络半径；目录中的未选规格不参与本次缓冲。
def selected_pipe_spec_ids() -> set[str]:
    ids = {ACTIVE_PIPE_SPEC}
    for segment in PIPE_SEGMENTS:
        ids.add(str(segment.get("core_spec", ACTIVE_PIPE_SPEC)))
        cover = segment.get("cover_spec")
        if cover:
            ids.add(str(cover))
    unknown = ids.difference(PIPE_SPECS)
    if unknown:
        raise ValueError(f"Unknown pipe specs: {sorted(unknown)}")
    return ids


ROUTE_MAX_ENVELOPE_RADIUS = max(
    float(PIPE_SPECS[spec_id]["outer_diameter"]) / 2.0
    for spec_id in selected_pipe_spec_ids()
)
PIPE_DIAMETER = 2.0 * ROUTE_MAX_ENVELOPE_RADIUS
PIPE_RADIUS = ROUTE_MAX_ENVELOPE_RADIUS
# 当前多管整改先按实体外缘相切验收：障碍物不增加额外壁间隙。
# 地面离地要求仍由 DEFAULT_GROUND_CLEARANCE 单独控制。
DEFAULT_OBSTACLE_CLEARANCE = 0.0
DEFAULT_GROUND_CLEARANCE = 150.0
DEFAULT_COMPONENT_SOLID = True
DEFAULT_SOFT_PENALTY = 1.0

# Component rules, matched by STEP filename or stem, case-insensitive.
SPECIAL_COMPONENT_RULES = {
    "ground": {
        "role": "ground",
        "clearance": 150.0,
        "boundary": "hard",
    },
    "see_through": {
        # 半透明显示对象只用于 CATIA 观察，不参与空间和软障碍评分。
        "role": "ignore",
        "clearance": 0.0,
        "solid": False,
        "boundary": "none",
    },
}

# Section space
SECTION_WIDTH_Y = 2100.0
SECTION_CENTER_Y = 0.0
# 本轮未提供独立地面；按代码默认参考 Z=-300，搜索上界为 Z=600，覆盖新起点。
# 这是本轮计算范围，不代表已经核实实际地面高度或离地净空。
SECTION_HEIGHT_ABOVE_GROUND = 900.0
SECTION_DX = 20.0
SECTION_DY = 20.0
X_PADDING_BEFORE_START = 100.0
X_PADDING_AFTER_GOAL = 100.0
X_RANGE = None

# Mesh and polygon cleanup
MESH_LINEAR_DEFLECTION = 8.0
MESH_ANGULAR_DEFLECTION = 0.5
MIN_FREE_REGION_AREA = 100.0
POLYGON_SIMPLIFY_TOLERANCE = 0.5
SOLID_LOOP_CLOSE_TOLERANCE = 8.0
SOLID_MIN_FILL_AREA = MIN_FREE_REGION_AREA
SOLID_FILL_FROM_BUFFER = True

# Section generation
# 当前 16 GB 主机处理整车网格，限制并发副本；不改变切片间距或几何精度。
SECTION_PARALLEL_WORKERS = 2
ENABLE_SPACE_CHECKPOINT = True

# Bidirectional route planner
ROUTE_SEGMENT_SAMPLE_STEP = 8.0
BIDIR_STATE_KEEP = 12
BIDIR_LOOKAHEAD_SECTIONS = 4

BIDIR_SMALL_STEP = 42.0
BIDIR_MEDIUM_STEP = 78.0
BIDIR_LARGE_Y_STEP = 125.0

BIDIR_TRUNK_STEP_DY_LIMIT = 45.0
BIDIR_TRUNK_STEP_DZ_LIMIT = 28.0
BIDIR_TRUNK_CLEAR_STRAIGHT_BONUS = 520.0

BIDIR_MIN_BRANCH_PROGRESS = 0.58
BIDIR_BRANCH_FORCE_AFTER_PROGRESS = 0.86
BIDIR_BRANCH_BLEND_DISTANCE = 520.0
BIDIR_BRANCH_TRIGGER_AREA_RATIO = 0.30

BIDIR_Z_OVERSHOOT_ALLOW = 28.0
BIDIR_Z_UP_PENALTY = 18.0
BIDIR_Z_ABOVE_GOAL_PENALTY = 120.0
BIDIR_END_DIRECTION_WEIGHT = 1800.0
BIDIR_DYNAMIC_CONNECT_DISTANCE = 80.0
BIDIR_DYNAMIC_MAX_STEPS = 1000

# Joint X/Y section lattice planner
JOINT_GRID_DZ = 20.0
JOINT_MAX_EXPANDED_NODES = 250000
JOINT_HEURISTIC_WEIGHT = 1.08
JOINT_ENDPOINT_TANGENT_LENGTH = 30.0
JOINT_SMOOTH_LOOKAHEAD = 80
JOINT_ENDPOINT_CONNECTOR_MAX_ANGLE_DEG = 35.0
JOINT_ENDPOINT_CURVE_SAMPLE_STEP = 6.0
JOINT_ENDPOINT_TRANSITION_LOOKAHEAD = 5
JOINT_ENDPOINT_MIN_BEND_RADIUS = 100.0
JOINT_ENDPOINT_MAX_TANGENT_ERROR_DEG = 3.0
JOINT_REQUIRE_SMOOTH_ENDPOINTS = True

# 多管整改阶段不叠加规划额外净空；实体相交仍由管外半径和硬障碍边界拒绝。
MAIN2_EXTRA_CLEARANCE = 0.0

SOFT_BAD_WEIGHT = 18000.0
ENGINEER_SOFT_BAD_WEIGHT = 1800.0
HARD_BAD_WEIGHT = 260000.0
SOFT_OBSTACLE_ENABLED = False
SMALL_BEND_PENALTY = 120.0

# Distance plot
DISTANCE_SAMPLE_STEP = 20.0
DISTANCE_Y_MAX = 40.0

# Outputs
SPACE_JSON = OUTPUT_DIR / "planning_space.json"
SPACE_CHECKPOINT_JSON = OUTPUT_DIR / "planning_space_checkpoint.json"
SPACE_HTML = OUTPUT_DIR / "planning_space.html"
SPACE_HTML_SECTION_STRIDE = 4
HTML_X_MARGIN = 1000.0
BIDIR_RESULT_JSON = OUTPUT_DIR / "route_bidirectional.json"
BIDIR_HTML = OUTPUT_DIR / "route_bidirectional.html"
BIDIR_DISTANCE_PNG = OUTPUT_DIR / "route_bidirectional_distance.png"

# Engineering pipe reconstruction from the main2 guide routes
# None means all main2 routes are converted into engineered candidates.
ENGINEERING_SOURCE_ROUTE_NAME = None
# 仅作为旧 route JSON 缺少半径字段时的几何兜底；空调管主流程使用 PIPE_SPECS。
ENGINEERING_BEND_RADIUS = 150.0
# 圆弧primitive的最大分段角。此项只控制CATIA弧段数量，不决定完整物理弯角上限。
ENGINEERING_ARC_SEGMENT_MAX_ANGLE_DEG = 90.0
# 单个制造弯（连续同圆弧段合计）的最大物理转角；可由每根管的工程参数覆盖。
ENGINEERING_PHYSICAL_MAX_BEND_ANGLE_DEG = 90.0
# 兼容旧调用方；新代码应明确使用上面两个独立参数。
ENGINEERING_MAX_BEND_ANGLE_DEG = ENGINEERING_ARC_SEGMENT_MAX_ANGLE_DEG
ENGINEERING_ARC_SAMPLE_ANGLE_DEG = 4.0
ENGINEERING_SIMPLIFY_TOLERANCE = 25.0
# Main3 主要布置转角数量上限，不包含起点和终点各自的必要切向过渡。
ENGINEERING_MAX_TURN_COUNT = 10
# 历史保留参数，当前主流程不使用；工程化硬下限来自 PIPE_SPECS.minimum_bend_radius。
ENGINEERING_MIN_BEND_RADIUS = 25.0
# 普通路线从搜索参考半径向规格硬下限递减的候选步长（mm），不逐弯缩小实际圆弧。
# 含大转角的路线使用下面的自适应步长，也可以选择大于参考值的统一半径。
ENGINEERING_BEND_RADIUS_STEP = 10.0
# 工程化阶段与规划阶段使用同一净空口径；当前额外安全带为 0 mm。
ENGINEERING_VALIDATION_EXTRA_CLEARANCE = 0.0
# Main3 的 Z 高度简化容差（mm）。0 表示关闭，防止无碰撞约束的 Z 插值侵入车身。
ENGINEERING_Z_SIMPLIFY_TOLERANCE = 0.0
ENGINEERING_MIN_SEGMENT_LENGTH = 40.0
# 圆弧切入两侧仍保留的最小直线长度。旧的固定 45% 限制会误拒绝端部
# 30 mm 切向锚点后的可制造 R15 圆弧，因此改为显式可审计的残余直线。
ENGINEERING_FILLET_MIN_STRAIGHT_MM = 5.0
# 含真实大转角的路线按该步长搜索可制造统一半径（mm）；最低值取规格硬下限，
# 搜索上界由各角切线余量估算，可超过搜索参考值；候选仍须通过几何与净空验收。
ENGINEERING_ADAPTIVE_BEND_RADIUS_STEP_MM = 1.0
# 历史兼容参数；物理弯角现在由 ENGINEERING_PHYSICAL_MAX_BEND_ANGLE_DEG 硬性校核。
ENGINEERING_ALLOW_LARGE_TURN_AFTER_DEG = 90.0
# 硬挂点中心线两侧的最小直线长度；挂点处必须沿同一切向穿过。
ENGINEERING_HARD_WAYPOINT_MIN_STRAIGHT_MM = 15.0
ENGINEERING_S_BEND_MIN_TURN_DEG = 110.0
ENGINEERING_S_BEND_MAX_SPAN = 420.0
ENGINEERING_S_BEND_MIN_DETOUR = 60.0
ENGINEERING_WIGGLE_SMOOTH_ROUTE_NAMES = ["04_bidir_axis_xy"]
ENGINEERING_WIGGLE_MIN_TURN_DEG = 55.0
ENGINEERING_WIGGLE_MAX_SPAN = 430.0
ENGINEERING_WIGGLE_MIN_DETOUR = 45.0
ENGINEERING_TUBE_SEGMENTS = 16
ENGINEERING_RESULT_JSON = OUTPUT_DIR / "route_engineered.json"
ENGINEERING_HTML = OUTPUT_DIR / "route_engineered.html"
