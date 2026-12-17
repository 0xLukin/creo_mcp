"""25-Year Veteran Industrial CAD & Transforming-Toy Knowledge Base (zero resident token tax).

Served strictly on demand via `creo://guide/{topic}` and `creo_guide`.
"""

from __future__ import annotations

import json
from typing import Any

from creo_v2.domain.errors import CreoV2Error, ErrorCode
from creo_v2.domain.tolerances import (
    M_SCREW_BOSS_TABLE,
    MATERIAL_SHRINKAGE_PCT,
    PLASTIC_TOLERANCE_TABLE,
)

GUIDE_TOPICS: tuple[str, ...] = (
    "dsl_ops",
    "selector_v2",
    "plastic_process",
    "tolerance_table",
    "toy_macros",
    "error_recovery",
    "sop",
    "astra_prompt",
)

_OP_EXAMPLES: dict[str, str] = {
    # --- Core & Phase 2/3 Advanced Surface / Injection Native Ops ---
    "extrude": (
        "op: extrude\nlabel: body_main\nplane: TOP\n"
        "profile: {type: rect, cx: 0.0, cy: 0.0, w: 26.8, h: 31.1}\n"
        "depth_mm: 14.0\ndraft_angle: -1.5  # Creo PRO_E_EXT_DRFT_ANG_VAL: <0 narrows along extrude/cut dir (positive draft), >0 flares outward; optional: depth_type: to_surface|to_next|through_all, to_surface_ref"
    ),
    "sketch_text": (
        "op: extrude\nlabel: logo_emboss\nplane: TOP\noffset_mm: 14.0\ndepth_mm: 0.4\n"
        "profile: {type: text, text: 'Q-TANK', origin: [-8.0, -2.0], height_mm: 4.0, angle_deg: 0.0}"
    ),
    "b_spline": (
        "op: extrude\nlabel: curved_hood\nplane: RIGHT\ndepth_mm: 24.0\n"
        "profile:\n  type: entities\n  entities:\n"
        "    - {type: b_spline, degree: 3, control_points: [[-18,0],[-14,11],[0,14],[14,10],[18,0]]}  # knots auto-clamped; 'spline' with points auto-interpolates to exact b_spline\n"
        "    - {type: line, start: [18,0], end: [-18,0]}"
    ),
    "revolve": (
        "op: revolve\nlabel: wheel_hub\nplane: FRONT\nangle_deg: 360.0\naxis: y\n"
        "profile: {type: polygon, points: [[2.0,0],[12.0,0],[12.0,4.0],[2.0,4.0]]}"
    ),
    "revolve_cut": (
        "op: revolve_cut\nlabel: bore_groove\nplane: FRONT\nangle_deg: 360.0\naxis: y\n"
        "profile: {type: rect, cx: 4.0, cy: 2.0, w: 1.5, h: 1.2}"
    ),
    "surface_offset": (
        "op: surface_offset\nlabel: inner_quilt\n"
        "reference: {select: face, where: {feature: '@cowl_surf'}, cardinality: one}\n"
        "distance_mm: 1.4\nside: negative  # creates independent PRO_QUILT (0 solid volume change)"
    ),
    "surface_thicken": (
        "op: surface_thicken\nlabel: cowl_shell\nreference: '@inner_quilt'\n"
        "thickness_mm: 1.4\nside: negative\nmode: add"
    ),
    "surface_loft": (
        "op: boundary_blend  # alias: surface_loft\nlabel: armor_cowl\n"
        "sections: ['@sec_1', '@sec_2', '@sec_3']\ncontinuity: G2  # free|G1|tangent|G2|curvature|normal\n"
        "boundary_conditions: [{boundary: first_section, condition: curvature}, {boundary: last_section, condition: tangent}]"
    ),
    "helical_sweep": (
        "op: helical_sweep\nlabel: return_spring\naxis_origin: [0,0,0]\naxis_dir: [0,0,1]\n"
        "radius_mm: 4.0\npitch_mm: 2.5\nturns: 5\nhandedness: right\nmode: add\n"
        "profile: {type: circle, cx: 0.0, cy: 0.0, r: 0.45}"
    ),
    "var_section_sweep": (
        "op: var_section_sweep\nlabel: taper_handle\n"
        "trajectory: {points: [[0,0,0],[0,0,15],[5,0,30]]}\nmode: add\n"
        "sections: [{t: 0.0, profile: {type: ellipse, rx: 4.0, ry: 3.0}}, {t: 1.0, profile: {type: ellipse, rx: 2.5, ry: 2.0}}]"
    ),
    "draft": (
        "op: draft\nlabel: split_outer_draft\nangle_deg: 1.5\nangle2_deg: -1.5\nsplit_by: neutral\n"
        "pull_dir: [0,0,1]\nselector: {select: face, where: {feature: '@body_main', role: side}, cardinality: many}"
    ),
    "round": (
        "op: round\nlabel: var_fillet\n"
        "variable_radii: [{t: 0.0, radius_mm: 1.2}, {t: 0.5, radius_mm: 2.5}, {t: 1.0, radius_mm: 1.2}]\n"
        "selector: {select: edge, where: {feature: '@body_main', role: top}, cardinality: one}"
    ),
    "shell": (
        "op: shell\nlabel: shell_main\nthickness_mm: 1.4\n"
        "open_faces: [{select: face, where: {feature: '@body_main', role: bottom}, cardinality: one}]\n"
        "spec_thicknesses: [{face: {select: face, where: {feature: '@body_main', role: top}, cardinality: one}, thickness_mm: 1.8}]"
    ),
    "traj_rib": (
        "op: traj_rib\nlabel: grid_ribs\nplane: TOP\noffset_mm: 1.4\n"
        "lines: [[[-8,-4],[8,-4]],[[-8,4],[8,4]],[[0,-6],[0,6]]]\n"
        "thickness_mm: 0.75\nheight_mm: 4.0\ndraft_deg: 0.8\ntop_round_mm: 0.25\nroot_round_mm: 0.3"
    ),
    "split_body": "op: split_body\nlabel: split_lr\nsplit_plane: RIGHT",
    "remove_body": "op: remove_body\nlabel: keep_left\nkeep_body_id: 1",
    "split_bodies": "op: split_bodies\noutput_dir: parts/split\nmode: independent\nassemble_into: asm/main.asm",
    "mirror_part": "op: mirror_part\noutput_path: parts/shell_r.prt\nmirror_plane: RIGHT\nmode: shell_pair_mirror\nstrategy: auto",
    "replace_surface": (
        "op: replace_surface\nlabel: match_cowl\n"
        "target_face: {select: face, where: {feature: '@body_main', role: top}, cardinality: one}\n"
        "replacement: {select: face, where: {feature: '@surf_outer'}, cardinality: one}"
    ),
    "pattern": "op: pattern\nlabel: vent_pat\nfeature: '@vent_slot'\ndirection: [1,0,0]\nspacing_mm: 3.0\ncount: 4",
    "mirror_feature": "op: mirror_feature\nlabel: mir_boss\nfeature: '@boss_fl'\nmirror_plane: RIGHT\nkeep_original: true",
    "datum_point": "op: datum_point\nlabel: pt_hinge\npoint: [12.0, 0.0, 6.0]\nname: PNT_HINGE",
    "set_parameter": "op: set_parameter\nvalues: {MATERIAL_NOTE: 'ABS_757', SHRINK_PCT: 0.5}",
    "modify_dim": "op: modify_dim\nlabel: tune_pin\nfeature: '@pin_fl_pin'\nsymbol: d3\ndelta_mm: -0.05",
    "suppress": "op: suppress\ntarget: '@temp_rib'\ninclude_dependencies: true",
    "resume": "op: resume\ntarget: '@temp_rib'",
    "delete_feature": "op: delete_feature\ntarget: '@obsolete_cut'\ninclude_dependencies: true",
    "import_geometry": "op: import_geometry\nlabel: imp_scan\nfile_path: refs/cowl.stp\nformat: step",
    "set_accuracy": "op: set_accuracy\naccuracy_mm: 0.001",
    # --- 13 Industrial Plastic & Transforming-Toy Macros (All Real Geometry) ---
    "macro:boss": (
        "op: macro:boss\nlabel: boss_fl\nscrew_size: M2.0\nwall_t_mm: 1.4\npoint: [8.0, 10.0, 1.4]\n"
        "height_mm: 6.5\nrecess_below_parting_mm: 0.2\ndraft_deg: 0.8\ninner_draft_deg: 0.5\n"
        "crater_relief: true\ngussets: 4\nadd_details: true\npull_dir: [0,0,1]"
    ),
    "macro:snap_fit": (
        "op: macro:snap_fit\nlabel: snap_l\nmolding_strategy: pass_through_hole\nwall_t_mm: 1.4\n"
        "point: [10.0, 0.0, 1.4]\nbeam_len_mm: 8.5\nbeam_t_mm: 1.0\nbeam_w_mm: 3.5\n"
        "tapered: true\nengagement_mm: 0.6\nlead_angle_deg: 30.0\nshutoff_draft_deg: 5.0\nadd_shutoff_draft: true"
    ),
    "macro:lip_groove": (
        "op: macro:lip_groove\nlabel: shell_lip\nside: lip\nwall_t_mm: 1.4\n"
        "outer_w_mm: 26.8\nouter_h_mm: 31.1\nclearance_mm: 0.08\naxial_gap_mm: 0.20\nbeauty_groove_mm: 0.25"
    ),
    "macro:rib_network": (
        "op: macro:rib_network\nlabel: inner_ribs\nwall_t_mm: 1.4\nrib_t_mm: 0.75\nheight_mm: 4.0\n"
        "draft_deg: 0.8\nroot_fillet_mm: 0.3\nribs: [{start: [-8.0, -4.0], end: [8.0, -4.0]}]"
    ),
    "macro:pin_hole_pair": (
        "op: macro:pin_hole_pair\nlabel: pin_front\nside: male\nfit: press_fit_pin\n"
        "nominal_dia_mm: 2.0\ncrush_ribs: 3\nbottom_gap_mm: 0.4\naxis: [0,0,1]\ndraft_deg: 0.5\nchamfer_mm: 0.35"
    ),
    "macro:mating_half": "op: macro:mating_half\nlabel: pin_fl_male\npair_id: boss_fl\nside: male",
    "macro:hinge_joint": (
        "op: macro:hinge_joint\nlabel: arm_hinge\njoint_type: pin_knuckle  # or c_clip | ball_socket\n"
        "side: both\nshaft_dia_mm: 2.5\nradial_gap_mm: 0.10\naxial_gap_mm: 0.12\nhard_stop_deg: [0, 180]"
    ),
    "macro:vent_array": (
        "op: macro:vent_array\nlabel: speaker_vents\npattern: rect  # or radial\nshape: slot  # or circle\n"
        "point: [0, 0, 1.4]\nrows: 2\ncols: 4\nslot_w_mm: 1.2\nslot_len_mm: 5.0\npitch_x_mm: 2.4\nmin_web_mm: 0.8"
    ),
    "macro:clearance_pocket": (
        "op: macro:clearance_pocket\nlabel: arm_relief\ncollision_point: [6.0, 2.0, 1.4]\n"
        "width_mm: 6.0\nheight_mm: 5.0\ndepth_mm: 1.2\nfillet_mm: 0.5\nclearance_margin_mm: 0.3\nwall_t_mm: 1.8"
    ),
    "macro:panel_line": (
        "op: macro:panel_line\nlabel: armor_seam\nwall_t_mm: 1.6\ngroove_w_mm: 0.4\ngroove_depth_mm: 0.35\n"
        "lines: [[[-10, 0], [10, 0]], [[0, -6], [0, 6]]]  # guards >=0.7T residual wall"
    ),
    "macro:gear": (
        "op: macro:gear\nlabel: turret_gear\nmodule_mm: 0.8\nteeth: 16\nface_width_mm: 4.0\n"
        "pressure_angle_deg: 20.0\nbacklash_mm: 0.05\nbore_dia_mm: 2.5\nd_flat_mm: 2.1\ndraft_deg: 0.5"
    ),
    "macro:ratchet_joint": (
        "op: macro:ratchet_joint\nlabel: shoulder_click\nteeth: 12\nouter_dia_mm: 10.0\ntooth_depth_mm: 0.65\n"
        "height_mm: 3.0\nbore_dia_mm: 3.0\nbidirectional: true\nadd_pawl: true\npawl_beam_len_mm: 6.5\nmaterial: POM"
    ),
    "macro:dovetail_slider": (
        "op: macro:dovetail_slider\nlabel: torso_rail\nprofile_type: dovetail  # or t_slot\nside: both\n"
        "length_mm: 18.0\nwidth_mm: 5.0\ndepth_mm: 2.5\nangle_deg: 60.0\nclearance_mm: 0.10\nadd_end_stop: true"
    ),
    "macro:magnet_pocket": (
        "op: macro:magnet_pocket\nlabel: hatch_mag\ninsert_type: magnet_disc  # or hex_nut\n"
        "diameter_mm: 4.0\ndepth_mm: 1.5\nclearance_mm: 0.06\nwall_t_mm: 2.4\nmin_bottom_wall_mm: 0.6"
    ),
    # --- High-Level MCP Tool Executable JSON Payloads ---
    "creo_dfm": (
        '{"target":"parts/shell_l.prt","optimize_pull_dir":true,"material":"ABS","nominal_wall_mm":1.4,'
        '"surface_finish":"texture_fine","render_heatmap":true,'
        '"interference_allowlist":[{"pair":["shell_l","shell_r"],"max_volume_mm3":0.10,"reason":"press_fit"}],'
        '"checks":{"tolerance_stackup":{"target_min_mm":0.02,"target_max_mm":0.18,'
        '"links":[{"name":"groove","nominal_mm":1.5,"tol_plus_mm":0.03,"tol_minus_mm":0.03,"sign":1},'
        '{"name":"lip","nominal_mm":1.4,"tol_plus_mm":0.03,"tol_minus_mm":0.03,"sign":-1}]},'
        '"snap_checks":[{"beam_t_mm":1.0,"beam_len_mm":8.5,"engagement_mm":0.6,"tapered":true}]}}'
    ),
    "create_skeleton": (
        '{"target":"asm/tank_top.asm","create":false,"actions":[{'
        '"action":"create_skeleton","skeleton_name":"L0_TANK_SKEL","overwrite":false,'
        '"datums":[{"type":"plane","name":"DTM_PARTING_Z","base":"XY","offset_mm":0.0},'
        '{"type":"plane","name":"DTM_SYM_X","base":"YZ","offset_mm":0.0},'
        '{"type":"axis","name":"AX_TURRET","plane1":"FRONT","plane2":"RIGHT"}],'
        '"parameters":{"WALL_T":1.4,"CLEARANCE_STD":0.10}}]}'
    ),
    "publish_geom": (
        '{"target":"asm/tank_top.asm","actions":[{'
        '"action":"publish_geom","target":"L0_TANK_SKEL.prt","name":"PUB_MASTER_IFACE",'
        '"refs":["DTM_PARTING_Z","DTM_SYM_X",{"kind":"axis","name":"AX_TURRET"},'
        '{"select":"face","where":{"feature":"@outer_quilt"},"cardinality":"one"}]}]}'
    ),
    "copy_geom": (
        '{"target":"asm/tank_top.asm","actions":[{'
        '"action":"copy_geom","target":"parts/qt_shell_l.prt","source":"L0_TANK_SKEL.prt",'
        '"assembly":"asm/tank_top.asm","publish_geom":"PUB_MASTER_IFACE",'
        '"name":"CG_FROM_MASTER","dependency":"automatic","enforce_skeleton_dag":true}]}'
    ),
    "creo_assemble": (
        '{"target":"asm/car_mode.asm","create":true,"actions":['
        '{"action":"create_skeleton","skeleton_name":"L0_TANK_SKEL"},'
        '{"action":"place","component":"parts/shell_l.prt","instance_name":"shell_l","constraints":[{"type":"default"}]},'
        '{"action":"place","component":"parts/arm.prt","instance_name":"arm_l",'
        '"joint":{"type":"cylinder","axis_asm_ref":"@a_hinge","axis_comp_ref":"@a_arm","min_limit":0,"max_limit":180}}],'
        '"check_interference":true,'
        '"interference_allowlist":[{"pair":["shell_l","shell_r"],"max_volume_mm3":0.10,"reason":"crush_rib_press_fit"}]}'
    ),
    "transform_sequence": (
        '{"target":"asm/mech_top.asm","actions":[],"transform_sequence":{'
        '"stages":[{"name":"unfold_arms","mode":"simultaneous","joints":[{"instance_name":"arm_l","dof_type":"rotate","start":0,"end":90,"step":15}]}],'
        '"swept_envelope_stl":{"output_path":"dist/arm_sweep.stl","target_components":["arm_l"]},"restore_initial":true}}'
    ),
    "kinematic_sweep": (
        '{"target":"asm/car_mode.asm","expected_revision":1,"actions":[],'
        '"kinematic_sweep":{"instance_name":"arm_l","start":0.0,"end":180.0,"step":15.0}}'
    ),
    "creo_export": (
        '{"target":"asm/dual_top.asm","output_dir":"dist/mold_pkg_8in1","mode":"factory_package",'
        '"bom_source_assembly":"asm/car_mode.asm","roundtrip_verify":true,'
        '"sla_preset":{"chord_height":0.015,"angle_control":0.5},'
        '"bom_metadata":{"material":"ABS","color_code":"PANTONE 294C","main_pull_dir":[0,0,1],'
        '"part_pull_dirs":{"shell_l":[0,0,1],"wheel":[1,0,0]}}}'
    ),
    "factory_package": (
        '{"target":"asm/dual_top.asm","output_dir":"dist/mold_pkg_8in1","mode":"factory_package",'
        '"bom_source_assembly":"asm/car_mode.asm","roundtrip_verify":true}'
    ),
    "batch_inspect": (
        '{"batch_targets":["models/QT_BODY.prt","models/QT_WHEEL.prt",{"target":"models/QT_CAR_ASM.asm","level":"interference"}],"level":"summary"}'
    ),
    "batch_model": (
        '{"verify":{"verify_mode":"memory_fast","auto_harden":true},"batch":['
        '{"target":"models/P1.prt","create":true,"part_profile":"thin_shell","ops":[{"op":"extrude","plane":"TOP","depth_mm":10,"draft_angle":-1.5,"profile":{"type":"rect","w":20,"h":15}}]},'
        '{"target":"models/P1.prt","create":false,"part_profile":"raw","ops":[{"op":"mirror_part","output_path":"models/P1_R.prt","mirror_plane":"RIGHT"}]}]}'
    ),
    "batch_dfm": (
        '{"optimize_pull_dir":true,"render_heatmap":true,"batch_targets":['
        '{"target":"models/P1.prt","material":"ABS","nominal_wall_mm":1.4},'
        '{"target":"models/GEAR.prt","material":"POM","nominal_wall_mm":1.8}]}'
    ),
    "assembly_preflight": (
        '{"target":"models/TOP.asm","preflight":{"dry_run":true,"clearance_min_mm":0.05,'
        '"instances":[{"instance_id":"BODY","part_id":"BODY","local_bbox":{"min":[-20,-15,0],"max":[20,15,20]},"fixed":true},'
        '{"instance_id":"ARM_L","part_id":"ARM","local_bbox":{"min":[0,-5,0],"max":[10,5,15]},"translation_mm":[19.5,0,2]}]}}'
    ),
    "creo_reverse": (
        '{"mode":"video_ingest","inputs":{"backend":"auto","media_paths":["raw/teardown.mp4"],'
        '"orbit_video_path":"raw/orbit.mp4","extract_ortho_frames":true,"timeout_seconds":120}}'
    ),
    "video_ingest": '{"mode":"video_ingest","inputs":{"backend":"paste","raw_payload":"{...}","orbit_video_path":"raw/orbit.mp4"}}',
    "image_trace": '{"mode":"image_trace","inputs":{"image_path":".creo_v2/ingest/keyframes/front.png","caliper_bbox_mm":[26.8,31.1],"part_id":"shell_l"}}',
    "caliper_blueprint": '{"mode":"caliper_blueprint","inputs":{"source_is_molded_sample":true,"verify_dimensions":{"shell_wall_mm":{"value_mm":1.4,"verified":true}}}}',
    "mesh_align": '{"mode":"mesh_align","inputs":{"mesh_path":"raw/cowl.stl","caliper_bbox_mm":[26.8,31.1,28.2],"origin_mode":"center_xy_min_z"}}',
    "mesh_slice": '{"mode":"mesh_slice","inputs":{"mesh_path":".creo_v2/ingest/cowl_aligned.stl","axis":"z","heights_mm":[2.0,6.0,10.0]}}',
    "fit_feedback": '{"mode":"fit_feedback","inputs":{"feedbacks":[{"pair_id":"pin_front","feeling":"tight","delta_mm":0.05}]}}',
}


def _build_tolerance_table_text() -> str:
    lines = ["# 25 年老法师：塑料玩具公差、3D 公差链、材质选型与三工艺手板补偿表"]
    for spec in PLASTIC_TOLERANCE_TABLE.values():
        r_lo, r_hi = spec.radial_clearance_mm
        a_lo, a_hi = spec.axial_clearance_mm
        lines.append(
            f"- {spec.category.value} ({spec.label}): 径向 {r_lo:+.2f}~{r_hi:+.2f}mm "
            f"(默认 {spec.default_radial_mm:+.2f}), 轴向避空 {a_lo:.2f}~{a_hi:.2f}mm; {spec.design_notes}"
        )
    shrink = ", ".join(f"{k}:{v}%" for k, v in MATERIAL_SHRINKAGE_PCT.items())
    lines.append(f"- 材质预设缩水率 (仅写 BOM，严禁 3D 放缩): {shrink}")
    screws = ", ".join(
        f"{s.screw_size}(孔Ø{s.pilot_hole_dia_mm}/外Ø{s.outer_dia_mm})"
        for s in M_SCREW_BOSS_TABLE.values()
    )
    lines.append(f"- 自攻螺丝柱标准: {screws}")
    lines.append(
        "- 材质搭配与强弱配合: ABS(刚性外壳) × POM(自润滑耐磨齿轮/棘轮/转轴/燕尾滑轨，杜绝 ABS×ABS 干磨异响); "
        "PP(耐折活页/柔韧卡扣); PVC(防滑软胶履带/轮胎); PC(高透件)。"
    )
    lines.append(
        "- 3D 公差链与 Safe-Steel 原则: 在 creo_dfm(checks={tolerance_stackup:...}) 跑 WC + RSS + 10,000 次 Monte-Carlo(Cpk=1.33)；"
        "模具减胶易加胶难，T1 试模公端偏下差、孔槽偏小留省模抛光余量。"
    )
    lines.append(
        "- 3D 打印手板三工艺独立补偿 (绝不修改 1:1 开模 Creo 源档): "
        "SLA(内孔+0.08/外轴-0.04, 倾斜30~45°内腔打支撑); SLS(内孔+0.15/外轴-0.05, 免支撑韧性最接近注塑); "
        "FDM(内孔+0.25/外轴-0.10, 卡扣与销轴必须平躺打印防层间脆断)。"
    )
    lines.append(
        "- 儿童玩具 EN71-1/ASTM F963 硬红线: 3+ 禁止可拆件落入 Ø31.7×25.4~57.1mm 小零件圆筒；全年龄段严禁活动机构出现 5~12mm 夹手缝隙。"
    )
    return "\n".join(lines)


def _guide_content(topic: str) -> str:
    if topic == "dsl_ops":
        return (
            "# YAML/JSON DSL Ops（全 40+ 原生高阶曲面/注塑内核 + 13 大工业宏）\n"
            "- 核心实体/编辑 op: datum_plane, datum_axis, datum_csys, datum_point, sketch(含 type:'text' 浮雕文字、type:'b_spline'(control_points+degree, knots可省) 与 type:'spline'(自动精确插值转 clamped b_spline 并焊合闭环)), "
            "extrude/extrude_cut(支持 depth_type=to_surface/to_next/through_all & draft_angle；注意 Creo PRO_E_EXT_DRFT_ANG_VAL 中无论拉伸还是切除均为 draft_angle < 0 负值沿拉伸/切入方向收窄为正拔模，正值会向外撑胖成倒拔模), revolve, revolve_cut, sweep, blend, hole, "
            "draft(支持 split_by 分型双向独立拔模 angle_deg/angle2_deg), round(支持 variable_radii 变半径倒圆), chamfer, "
            "shell(支持 spec_thicknesses 局部变壁厚抽壳), rib, traj_rib(轨迹筋带内置拔模+顶/根圆角), pattern, mirror_feature, "
            "split_body, split_bodies, remove_body, mirror_part, replace_surface, import_geometry, set_accuracy, set_parameter, suppress, resume, delete_feature, modify_dim。\n"
            "- 高阶外观曲面 op: surface_offset(真曲面偏移产出独立 PRO_QUILT, 体积变化=0), surface_thicken(实体加厚), solidify, "
            "surface_loft/boundary_blend(已解锁 G2 曲率连续与 4 边界条件), helical_sweep(螺旋扫描弹簧/螺纹), var_section_sweep(变截面扫描)。\n"
            "- 13 大真几何宏: boss, snap_fit, lip_groove, rib_network, pin_hole_pair, mating_half, hinge_joint, "
            "vent_array, clearance_pocket, panel_line, gear, ratchet_joint, dovetail_slider, magnet_pocket。\n"
            "- 预检自动护航: compile_model_plan 已内置微米焊点闭合(0.005mm)、自交预杀与 G1/G2 放样链校验。\n"
            "- 传 op_name 查可执行范例，如 op_name='surface_offset'|'traj_rib'|'macro:gear'|'creo_assemble'|'transform_sequence'|'creo_dfm'。"
        )
    if topic == "selector_v2":
        return (
            "# Selector v2 唯一语义选择器（全 40+ 原生 op 通用）\n"
            "格式: {select: face|edge|body|datum|feature, where: {feature, role(top|bottom|side|inner|outer), "
            "normal:[x,y,z], adjacent_normals, point:[x,y,z], bbox:{min,max}, curve_type(line|arc|circle), "
            "radius_mm, length_mm, area_mm2, tol_mm:0.05, tol_deg:1.0}, cardinality: one|many, expected_count?}\n"
            "- 稳定选面铁律: ① feature:'@label' + normal/role 锚定；② 曲面密集区按 candidates 补 point:[x,y,z] 或 bbox；"
            "③ 裸 ID 必须附版本锁 {id: 42, at_revision: 7}，版本漂移离线拒 STALE_REVISION。\n"
            "- 若执行期报 SELECTOR_NOT_FOUND/AMBIGUOUS，auto_heal=True 会自动按轮次放宽 tol_mm/tol_deg/bbox 与 cardinality='many' 重试。"
        )
    if topic == "plastic_process":
        return (
            "# 塑料壳体双路线工艺铁律 & Top-Down 三级骨架 DAG 架构铁律\n"
            "【单件薄壁壳体路线 A (推荐)】: ① set_accuracy(0.001) + 外形实体/曲面(G2 boundary_blend) → ② split_body 沿分型面拆体 → "
            "③ 分型双向外拔模(draft.split_by) + 外大圆角(R_out ≥ T+0.3mm, 可用 variable_radii) → ④ 开口抽壳(支持 spec_thicknesses 局部加厚) → "
            "⑤ mirror_part(shell_pair_mirror) 生成对称壳坯 → ⑥ 内构(13 大宏 + traj_rib 轨迹筋 + 草图浮雕文字)。\n"
            "【复杂曲壳成壳路线 C (防抽壳崩壳)】: 用 surface_offset 真曲面偏移产出独立 Quilt → surface_thicken 加厚成壳！\n"
            "【16~500 件 Top-Down 三级主控骨架 DAG 铁律（杜绝循环参照！）】:\n"
            "- 严格单向流动: `L0 总控骨架 (主分型面/总包络/全局参数)` → `L1 模组骨架` → `L2 终端零件`。\n"
            "- 严禁 L2 兄弟零件互相 Copy Geometry 或向上反向参照！全部共享接口必须由上游骨架 v2_publish_geom 发布、下游单向 v2_copy_geom 订阅（查三件套 JSON 范例请调 `creo_guide(topic='dsl_ops', op_name='create_skeleton'|'publish_geom'|'copy_geom')`）。\n"
            "- 百件大装配轻量化: 用 creo_assemble actions 中的 simprep 将非当前编辑模组设为 graphics/exclude，标准螺丝/销钉用 famtable 管理。"
        )
    if topic == "tolerance_table":
        return _build_tolerance_table_text()
    if topic == "toy_macros":
        return (
            "# 13 大工业级塑胶与变形玩具真几何宏手册（零空壳、全部真实 3D 特征）\n"
            "【核心 6 大注塑宏】:\n"
            "1. macro:boss: 自攻螺丝柱（自动生根圆角/倒角/拔模/火山口减胶槽 crater_relief/梯形加强筋 gussets）。\n"
            "2. macro:snap_fit: 锥形悬臂卡扣（强制选 pass_through_hole|lifter，真开 ≥3°~5° 穿孔插穿面，ABS 应变 <3.5%）。\n"
            "3. macro:lip_groove: 矩形/异形止口（径向 0.05~0.10、轴向避空 0.15~0.25 + 整周 0.2~0.3mm 美工线）。\n"
            "4. macro:rib_network: 加强筋网格（0.5~0.6T, 顶≥0.4mm, H≤3T, 带拔模+根圆角）。\n"
            "5. macro:pin_hole_pair / mating_half: 定位/压筋紧配销孔（3~4 条压筋 + 导角 + 底隙 0.3~0.5mm）。\n"
            "6. macro:hinge_joint: pin_knuckle / c_clip / revolve 360° ball_socket + 扇环物理限位挡块。\n"
            "【新增 7 大量产与变形机构宏】:\n"
            "7. macro:vent_array: 矩形/环形发声透气孔阵列，自动拦截 <0.8mm 模具薄钢料筋宽。\n"
            "8. macro:clearance_pocket: 对接 transform_sequence 碰撞重心，自动切平滑 R0.5 避位凹槽。\n"
            "9. macro:panel_line: 机甲分色刻线凹槽，硬守卫剩余壁厚 ≥0.7T。\n"
            "10. macro:gear: 参数化渐开线直齿轮（模数/齿数/20°压力角/侧隙 + 中心孔/D 轴防转扁位）。\n"
            "11. macro:ratchet_joint: 咔嗒棘轮关节（双向/单向齿 + 悬臂弹片自动校核 POM/ABS 弯曲应变）。\n"
            "12. macro:dovetail_slider: 燕尾/T 槽变形滑轨公母对 + 终点限位止挡 + 滑动间隙。\n"
            "13. macro:magnet_pocket: 磁铁圆片/防转六角螺母嵌槽 + 底部安全壁厚保护。\n"
            "查具体参数示例请传 op_name（如 op_name='macro:gear'）。"
        )
    if topic == "error_recovery":
        return (
            "# 外科手术自愈闭环 (auto_heal=True) & 老工再生排障决策树\n"
            "【creo_model 第一代外科手术自愈 5 大自动策略（默认最多 3 轮，实时推送进度，失败全量回滚）】:\n"
            "1. ROUND_RADIUS_TOO_LARGE → 第1/2轮二分降级半径(0.65x→0.40x)并关链传播，第3轮安全切除爆裂装饰圆角保主实体。\n"
            "2. SHELL_SHARP_CORNER → 第1轮在 ≥0.8mm 红线内微调抽壳壁厚，第2轮自动切换为老工曲面成壳 `surface_offset + surface_thicken`！\n"
            "3. SKETCH_CONSTRAINT → 自动微米焊合缺口并按阶梯提升 `geometry_tolerance_mm` (0.002→0.005mm)。\n"
            "4. SELECTOR_NOT_FOUND / AMBIGUOUS / MISSING_REFERENCE → 自动放宽 tol_mm/tol_deg/bbox 并切换 cardinality='many'。\n"
            "5. DRAFT_FAILED → 自动递减拔模角(≥0.5°)或切换 `split_by='neutral'` 分型双向拔模。\n"
            "【人工介入与 11 错误码速查】:\n"
            "- VALIDATION_ERROR: 工艺/EN71/DAG环路/交付 5 重质量门禁阻断 → 按 fix_hint 与落盘报告修正。\n"
            "- STALE_REVISION / BASELINE_DRIFT: 先 creo_inspect 刷新 revision。\n"
            "- UNKNOWN_OUTCOME: 写锁已激活！严禁盲目重写，先 creo_recover(inspect_lock) → reconcile_rollback|reconcile_accept。\n"
            "- DAEMON_UNAVAILABLE: 调 creo_session(restart_daemon)；缺 exe 调 creo_recover(action='rebuild_worker', apply=True)。"
        )
    if topic == "sop":
        return (
            "# 塑料/变形玩具实物逆向 → 对标 Q 战车工厂成品图建模 → 八合一开模交付 SOP\n"
            "Step 1 实物采集与 L1_HARD 核销: 录 2min 拆机量测视频(1cm 垫板、圆孔报直径 Ø) + 10s 长焦(≥40cm 2x/3x)环拍 → "
            "`creo_reverse(video_ingest)` 建初始骨架并抽正交帧 → 核销《复核清单》由 `caliper_blueprint` 升格 L1_HARD 并锁定 1:1 成品名义尺寸。\n"
            "Step 2 Top-Down 单向主控骨架（根治战车式蜘蛛网互参）: `creo_assemble` 调 `create_skeleton` + `publish_geom` + `copy_geom(enforce_skeleton_dag=True)` "
            "建立严格 `L0 总控骨架 → L1 模组骨架 → L2 零件` 零循环参照体系；百件大装配配合 `simprep` 轻量化与 `famtable` 标准件库。\n"
            "Step 3 战车级壳体造型与实物照定量校准: 走路线 A（`split_body` 分型 + `draft.split_by` + `round.variable_radii` + `shell.spec_thicknesses`）"
            "或曲壳路线 C（G2 `boundary_blend` + `surface_offset` 真曲面偏移 + `surface_thicken` 成壳），用 `mirror_part(shell_pair_mirror)` 得对称右壳坯，"
            "全程开启 `creo_model(auto_heal=True)` 外科自愈 → `creo_render(mode='compare')` 对照实物正交照算定量 IoU / Chamfer 误差并按中文建议修模。\n"
            "Step 4 13 大塑胶/变形宏 + 多关节变形包络扫掠: 下放 BOSS/穿孔卡扣/止口/加强筋/轨迹筋/压筋销/铰链/齿轮/棘轮/燕尾滑轨/磁铁槽/刻线/文字浮雕 → "
            "`creo_assemble(transform_sequence=...)` 跑多关节协同变形剧本，抓动态碰撞并导出扫掠包络 STL，直接用建议参数下放 `macro:clearance_pocket` 切避位槽。\n"
            "Step 5 最优开模寻优 + 手板试装反调 + 八合一开模包签发: `creo_dfm(optimize_pull_dir=True, render_heatmap=True, checks={tolerance_stackup, snap_checks, shaft_checks})` "
            "全量体检 → 导高精度 SLA STL 试装并走 `fit_feedback` 原地 `modify_dim` 调松紧 → `creo_export(mode='factory_package', bom_source_assembly=...)` 一键签发：\n"
            "  01_Creo_Native (Purge+0.001mm+ASCII+0循环参照) | 02_Mold_CAD_Universal (STEP+X_T 100%反向重导零破面) |\n"
            "  03_SLA_Prototype_STL (高精度STL+SLA/SLS/FDM三工艺补偿参数) | 04_DFM_And_Interference (全量热力图+剖面图+模具评审简报HTML/MD) |\n"
            "  05_Mold_BOM (.csv/.md 含防双形态翻倍+缩水率+穴数与开模成本) | 06_2D_Critical_Drawings (关键件/装配 .drw/.pdf/.dxf) |\n"
            "  07_Exploded_Assembly_Views (彩色爆炸图+工厂装配要点) | 08_QA_Signoff_Certificate (5重零红线硬签发证书，任一未过 100% 硬阻断！)\n"
            "\n【100x 极速批处理实战范式（≤ 5 次工具调用交付 16~100+ 零件，交付标准零缩水）】:\n"
            "1. 1 次批量 CT 扫描: `creo_inspect(batch_targets=[全套原厂零件与总装], level='summary')`（<5s 拿全套尺寸/体积/干涉基线）。\n"
            "2. 0 秒离线预演防返工: `creo_assemble(target='...', preflight={dry_run:true, instances:[...]})` 毫秒级清零 3D 装配碰撞并取 `suggested_shifts`；配合 `auto_harden=True` 离线自动注入安全负号拔模角、圆角与减胶槽。\n"
            "3. 1 次极速批量建全套零件: `creo_model(batch=[...], verify_mode='memory_fast', auto_harden=True)` 单次 IPC 共享暖会话跳过冷重载，提速 4×~6× 一次建成全套零件与镜像件。\n"
            "4. 1~2 次骨架前置总装 + 变形扫掠 + 批量 DFM: `creo_assemble(actions=[create_skeleton, place...], transform_sequence=...)`（自动先建骨架后装子件）→ `creo_dfm(batch_targets=[...], optimize_pull_dir=True)` 单份 BVH 零重复三角化 <1.5s 全检。\n"
            "5. 1 次并行八合一开模交付: `creo_export(mode='factory_package')` 自动走 `batch_dfm` + 多核并行热力图渲染与全套 STEP/X_T 往返硬签发（范例查 `op_name='batch_inspect'|'batch_model'|'batch_dfm'|'assembly_preflight'`）。"
        )
    if topic == "astra_prompt":
        return (
            "# 拆机视频结构化逆向提取 Prompt（结果贴回 creo_reverse(mode='video_ingest', inputs={backend:'paste', raw_payload:...})）\n"
            "你是资深塑料玩具模具逆向工程师。请观看拆机视频并听写全部口述卡尺读数，**仅输出单个严格合法的 JSON 代码块**：\n"
            "1. `parts`: [{part_id(ASCII<=31字), display_name, quantity, material(ABS|POM|PP|PVC|PC), "
            "surface_finish(polish|spark_erode|texture_fine|texture_heavy), part_profile(thin_shell|solid_mechanism|wheel_revolve|raw), "
            "main_pull_dir?:[0,0,1], symmetry_pair_of?, asymmetry_notes?, bbox_mm:[X,Y,Z]?, nominal_wall_mm?}]\n"
            "2. `dimensions`: {dim_key: {value_mm, raw_value_mm, source(audio_spoken|astra_vision|inferred), confidence(0~1), "
            "verified:false, evidence_ts:'MM:SS.s', criticality(critical_mating|envelope|wall_draft|cosmetic), part_id?, "
            "is_diameter:true|false|null, screen_value_mm?, audio_value_mm?, notes?}}\n"
            "3. `mating_pairs`: [{pair_id, fit_category(locating_pin|press_fit_pin|moving_joint|shell_lip_groove), "
            "male_part, female_part, nominal_diameter_mm, center_xyz_mm:[x,y,z], axis:[0,0,1], parting_z_mm:0.0, verified:false}]\n"
            "4. `keyframe_hints`: [{part_id, view(front|back|left|right|top|bottom), timestamp_s, notes?}]\n"
            "5. `kinematic_notes`: [...], `audio_track_analyzed`: true, `raw_transcript_summary`: '<=300字摘要'。\n"
            "铁律：圆孔/插销一律以直径 Ø 记且 is_diameter=true；视觉估算一律标 source='astra_vision' 严禁冒充 caliper！"
        )
    raise CreoV2Error(
        ErrorCode.VALIDATION_ERROR,
        f"Unknown guide topic '{topic}'. Allowed: {', '.join(GUIDE_TOPICS)}.",
        stage="guide",
    )


def get_guide_text(topic: str, *, op_name: str | None = None) -> str:
    """Return concise engineering guide markdown for a topic, optionally narrowed to one op_name or tool."""
    if topic not in GUIDE_TOPICS:
        raise CreoV2Error(
            ErrorCode.VALIDATION_ERROR,
            f"Unknown guide topic '{topic}'. Allowed: {', '.join(GUIDE_TOPICS)}.",
            stage="guide",
        )
    if op_name:
        key = op_name.strip()
        if key in _OP_EXAMPLES:
            lang = "json" if _OP_EXAMPLES[key].lstrip().startswith("{") else "yaml"
            return f"# Example: {key}\n```{lang}\n{_OP_EXAMPLES[key]}\n```"
        return (
            f"No dedicated snippet for '{key}'. Available op examples: "
            f"{', '.join(sorted(_OP_EXAMPLES))}\n\n{_guide_content(topic)}"
        )
    return _guide_content(topic)


def format_guide_response(topic: str, *, op_name: str | None = None) -> dict[str, Any]:
    text = get_guide_text(topic, op_name=op_name)
    return {
        "ok": True,
        "topic": topic,
        "op_name": op_name,
        "content": text,
    }


def serialize_session_snapshot_resource(snapshot_dict: dict[str, Any]) -> str:
    return json.dumps(snapshot_dict, ensure_ascii=False, indent=2)
