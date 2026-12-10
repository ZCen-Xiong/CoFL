"""Frozen-field AMB rollouts with wide forward pair search and measured safety."""
from argparse import ArgumentParser
from collections import Counter
from contextlib import contextmanager
from dataclasses import asdict, replace
from datetime import datetime
import fcntl
import hashlib
import json
from pathlib import Path
import subprocess
import time

import numpy as np
from PIL import Image

from cofl.experiments.cofm_actual_endpoint_closed_loop import GEOMETRY, clearance
from cofl.experiments.cofm_feedback_audit import plane_audit
from cofl.experiments.cofm_forward_endpoint_evaluate import frozen_field, local_field, mask_query
from cofl.experiments.cofm_long_train import atomic_json
from cofl.experiments.cofm_map_benchmark import field_sampler
from cofl.experiments.cofm_research_bounded_adapters import matched_world
from cofl.experiments.cofm_storage import require_headroom
from cofl.generation import matterport_worker
from cofl.planning.wide_streamline_guidance import ObservedSurfaces, WideStreamlineGuidance, WIDE_WIDTHS
from cofl.planning.endpoint_section_bridge import EndpointSectionPlanner, SectionBridgeConfig
from cofl.planning.transverse_endpoint_flow import TransverseConfig, TransverseEndpointPlanner
from cofl.planning.transverse_seed_margin import (
    FlowPrefixConfig, SeedMarginConfig, TransverseMarginFitPlanner, TransverseMarginPlanner, TransversePrefixFitPlanner,
    TransverseConePreviewPlanner, TransverseConePreviewFitPlanner, TransverseStationFitPlanner,
)
from cofl.planning.transverse_span_fit import SpanFitConfig, TransverseSpanFitPlanner
from cofl.planning.dual_endpoint_tracking import (DualEndpointTrackingPlanner, DualTrackConfig,
    StationTrackConfig, StationTrackingPlanner, TwinStationConfig, TwinStationPlanner,
    TwinHistoryConfig, TwinHistoryPlanner)
from cofl.planning.contiguous_section import ContiguousConfig, ContiguousSectionPlanner
from cofl.planning.chord_flow import ChordFlowConfig, ChordFlowPlanner

# 2026-12-03 rule: first transverse pair, CoFL-S integration, hold-first / least-contraction tracking.
DUAL_METHODS = {
    "dual": {},
    "dual_literal_stride": dict(stride_growth=1.),
    "dual_margin": dict(measured_clearance_m=.03),
    "dual_next_section": dict(later_sections=40),
    "dual_old_integral": dict(integration_method="old_synchronous"),
    "dual_old_seeds": dict(seed_method="old_lattice"),
    "dual_free_seed": dict(seed_measured_clearance_m=.02),
    # Privileged diagnostic: fixed-world PointTeacher field, same depth-supported query cone and tracker.
    "dual_teacher": {},
    # Privileged upper bounds: teacher queried everywhere (no camera support restriction), then also
    # the planner's own safety check on the truth scan surface instead of measured depth hits.
    "dual_teacher_full": {},
    "dual_teacher_oracle": {},
}
FULL_DOMAIN = ("dual_teacher_full", "dual_teacher_oracle", "station_teacher_oracle")
# Station-indexed span anticipation variant (developed after the first formal round).
STATION_METHODS = {"station": {}, "station_teacher": {}, "station_teacher_oracle": {}}
# Twin-goal fields (goal +/- 0.4 m on the goal perpendicular), nearest 80 cm perpendicular, station-indexed
# contraction on sight (user design, 2026-12-03 15:30 JST). The frozen network is queried once per goal.
TWIN_METHODS = {"twin_station": {}, "twin_station_clamp": dict(clamp_to_min_span=True),
                "twin_station_margin": dict(clamp_to_min_span=True, seed_support_margin_m=.05)}
# History-frame tip seeding (user design 16:40): the network is also run on the last N single frames.
HISTORY_METHODS = {f"twin_history_{n}": dict(history_frames=n) for n in (1, 2, 3, 4, 6, 8, 10, 14, 20)}
# Same, with start-up history rendered behind the start (user decision 17:05 JST).
HISTORY_METHODS.update({f"twin_history_pre_{n}": dict(history_frames=n, preroll_frames=n)
                        for n in (4, 5, 6, 7, 8, 10, 12, 14, 20)})
TWIN_METHODS.update(HISTORY_METHODS)
# Contiguous forward section search (user rule, 2026-12-03 23:00 JST; study contiguous-section-20261204).
# Each entry: (planner class name, config overrides). Evaluation options (contact threshold, start alignment)
# live in the config so the protocol records them.
CONTIG_METHODS = {
    # Main: contiguous section + twin goals + 8 history frames (+8 start-up) + Arm1-to-goal start + 0 contact.
    "contig": ("contiguous", {}),
    "contig_single": ("contiguous", dict(twin=False, terminal_sink_ignore_m=.35)),
    "contig_2cm": ("contiguous", dict(measured_clearance_m=.02, contact_clearance_m=.02)),
    "contig_teacher_oracle": ("contiguous", {}),
    **{f"contig_n{n}": ("contiguous", dict(history_frames=n, preroll_frames=n)) for n in (4, 5, 6, 10, 12)},
    # Implementation-choice variants (dev evidence 23:20 JST: all vetoes sit within -4..+2 mm of the threshold,
    # i.e. the planner selects motions at the measured-map limit and the truth lands a few mm below it).
    # Planner margin on the measured depth map only; truth veto and audit stay at the authorized 0.
    **{f"contig_m{mm}": ("contiguous", dict(measured_clearance_m=mm / 1000)) for mm in (5, 10)},
    # Dev evidence 23:20 JST: 6/10 teacher-oracle train routes stop at period 0 because one chain end sits next to
    # an obstacle and no section within the 0.30 m backoff integrates >= 10 steps. Backoff over the whole chain.
    "contig_bk": ("contiguous", dict(max_backoff_m=5.)),
    "contig_bk_teacher_oracle": ("contiguous", dict(max_backoff_m=5.)),
    # Dev evidence 23:35 JST: train routes need to go around furniture/wall corners; the straight goal line runs
    # into them and the chain follows it. Scan axis toward the end of the COG's own streamline (named variant).
    "contig_flow": ("contiguous", dict(scan_axis="cog_streamline")),
    "contig_flow_m10": ("contiguous", dict(scan_axis="cog_streamline", measured_clearance_m=.01)),
    "contig_flow_teacher_oracle": ("contiguous", dict(scan_axis="cog_streamline")),
    # Dev evidence 00:00 JST: chains whose two ends straddle a post or a wall end (support is per end only).
    "contig_cf": ("contiguous", dict(chord_free=True)),
    "contig_cf_m10": ("contiguous", dict(chord_free=True, measured_clearance_m=.01)),
    "contig_cf_teacher_oracle": ("contiguous", dict(chord_free=True)),
    # Dev evidence 00:20 JST: with chord-free sections the dominant stop is "no forward motion passes the measured
    # map" in front of furniture; optional lateral-yield variant.
    "contig_cf_y": ("contiguous", dict(chord_free=True, lateral_yield=True)),
    "contig_cf_y_m10": ("contiguous", dict(chord_free=True, lateral_yield=True, measured_clearance_m=.01)),
    "contig_cf_y_teacher_oracle": ("contiguous", dict(chord_free=True, lateral_yield=True)),
    # Controls under the same contact threshold: endpoint-start (history tip) and first 80 cm section.
    "hist8_c0": ("history", dict(history_frames=8, preroll_frames=8, measured_clearance_m=0.)),
    "hist8_c0_align": ("history", dict(history_frames=8, preroll_frames=8, measured_clearance_m=0.)),
    "first80_c0_align": ("station", dict(clamp_to_min_span=True, measured_clearance_m=0.)),
    # 23:45 JST, train+validation evidence: hist8_c0 8/73 > contig 4/73; same planner margin as contig_m10.
    "hist8_c0_m10": ("history", dict(history_frames=8, preroll_frames=8, measured_clearance_m=.01)),
    # Post-hoc privileged diagnostic after the locked final run (00:45 JST, not part of the preregistration):
    # the final configuration with PointTeacher fields and the truth scan map.
    "hist8_c0_align_teacher_oracle": ("history", dict(history_frames=8, preroll_frames=8, measured_clearance_m=0.)),
    # Chord-flow route (user, 2026-12-04 11:30 JST; study chord-flow-20261204): L/R twin fields, open look-back
    # (all episode frames), chord flow on sections and paired curves, integration to the terminal goals.
    "cflow": ("chordflow", {}),
    "cflow_h8": ("chordflow", dict(history_frames=8)),             # look-back limited to the last 8 frames
    "cflow_k100": ("chordflow", dict(integrate_to_goal=False)),    # CoFL-S 100-step integration
    "cflow_nochord": ("chordflow", dict(chord_support=False, curve_chord_check=False)),
    "cflow_single": ("chordflow", dict(twin=False, terminal_sink_ignore_m=.35)),
    "cflow_teacher_oracle": ("chordflow", {}),
    # Dev evidence 11:45 JST (teacher oracle, 5/10 train routes): one tip's curve goes sideways (along a wall toward
    # the door); goal-axis station pairing ends the reference after one pair. Equal-arc pairing (named variant).
    "cflow_arc": ("chordflow", dict(arc_pairing=True)),
    "cflow_arc_teacher_oracle": ("chordflow", dict(arc_pairing=True)),
    # Dev evidence 11:55 JST (route plots): the greedy chain hugs the straight goal line and stops when one end
    # touches a post / wall end although a W-wide corridor bends around it. Connected-corridor search (named).
    "cflow_dp": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead")),
    "cflow_dp_teacher_oracle": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead")),
    # Dev evidence 12:05 JST: cflow_dp train routes reach far but end in truth vetoes of -0.3..-15 mm (network) /
    # -0.3 mm (teacher): the planner moves at exactly 0 measured clearance. Planner-side margins (truth veto, audit at 0).
    "cflow_dp_m10": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead",
                                       measured_clearance_m=.01)),
    "cflow_dp_m10_cm3": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead",
                                           measured_clearance_m=.01, corridor_margin_m=.03)),
    # Dev evidence 12:05 JST: cflow_dp_m10 train failures are measured stops / vetoes with the chord corridor clear;
    # the Arm1/3 rotors reach 0.785 - W/2 ahead of / behind the chord. Cross-footprint corridor (named).
    "cflow_dp_m10_x": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead",
                                         measured_clearance_m=.01, corridor_cross=True)),
    "cflow_dp_m10_x_teacher_oracle": ("chordflow", dict(corridor_search=True, arc_pairing=True,
                                                        pursuit_mode="lookahead", measured_clearance_m=.01,
                                                        corridor_cross=True)),
    # Dev evidence 12:08 JST: all remaining cflow_dp_m10 vetoes are rotor_2 / rotor_4 (chord ends, +/-90 deg off the
    # camera; measured map from older oblique views) at -0.3..-16 mm. Larger planner-side measured margins.
    **{f"cflow_dp_m{mm}": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead",
                                             measured_clearance_m=mm / 1000)) for mm in (20, 30)},
    # Attribution controls of the final configuration (declared in preregistration.json before the test run).
    "cflow_dp_m10_h8": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead",
                                          measured_clearance_m=.01, history_frames=8)),
    "cflow_dp_m10_single": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead",
                                              measured_clearance_m=.01, twin=False, terminal_sink_ignore_m=.35)),
    # Post-lock development (12:20 JST, dev / train+validation only): seen-tip check (named variant, not preregistered).
    "cflow_dp_m10_seen": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead",
                                            measured_clearance_m=.01, seen_tips=True)),
    # User design restated 21:30 JST: twin goals at +/- half the current Arm2/4 span (fixes the fixed 0.40 m offset).
    "cflow_dp_m10_span": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead",
                                            measured_clearance_m=.01, twin_offset_from_span=True)),
    # overnight-20261205 B1 (implementation choice): margin hysteresis against the graze deadlock.
    "cflow_dp_m10_span_hyst": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead",
                                               measured_clearance_m=.01, twin_offset_from_span=True,
                                               margin_hysteresis=True)),
    "cflow_dp_m10_span_hyst_teacher_oracle": ("chordflow", dict(corridor_search=True, arc_pairing=True,
                                                                pursuit_mode="lookahead", measured_clearance_m=.01,
                                                                twin_offset_from_span=True, margin_hysteresis=True)),
    # overnight-20261205 B3 (existing lateral yield) and B4 (clearance repair); implementation choices.
    "cflow_dp_m10_span_y": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", measured_clearance_m=.01, twin_offset_from_span=True, lateral_yield=True)),
    "cflow_dp_m10_span_y_teacher_oracle": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", measured_clearance_m=.01, twin_offset_from_span=True, lateral_yield=True)),
    "cflow_dp_m10_span_rep": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", measured_clearance_m=.01, twin_offset_from_span=True, clearance_repair=True)),
    "cflow_dp_m10_span_rep_kf": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", measured_clearance_m=.01, twin_offset_from_span=True, clearance_repair=True, known_free=True)),
    "cflow_dp_m10_span_rep_kfp": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", measured_clearance_m=.01, twin_offset_from_span=True, clearance_repair=True, known_free=True, persistent_map=True)),
    "cflow_dp_m10_span_rep7_kfp": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", measured_clearance_m=.01, twin_offset_from_span=True, clearance_repair=True, known_free=True, persistent_map=True, repair_on=("collision_measured", "no_forward_progress", "integration_support"))),
    "cflow_dp_m10_span_rep7_teacher_oracle": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", measured_clearance_m=.01, twin_offset_from_span=True, clearance_repair=True, repair_on=("collision_measured", "no_forward_progress", "integration_support"))),
    "cflow_dp_m10_span_rep8_kfp": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", measured_clearance_m=.01, twin_offset_from_span=True, clearance_repair=True, known_free=True, persistent_map=True, repair_on=("collision_measured", "no_forward_progress", "integration_support"), repair_widen=True, repair_angles_deg=(0., 10., 20., 35., 50., 70., 90., 110.), repair_yaw_deg=(0., 3., 6., 8.5), repair_stride_fractions=(1., .5, .25))),
    "cflow_dp_m10_span_rep8_teacher_oracle": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", measured_clearance_m=.01, twin_offset_from_span=True, clearance_repair=True, repair_on=("collision_measured", "no_forward_progress", "integration_support"), repair_widen=True, repair_angles_deg=(0., 10., 20., 35., 50., 70., 90., 110.), repair_yaw_deg=(0., 3., 6., 8.5), repair_stride_fractions=(1., .5, .25))),
    # B9a: B6 + 2 cm reference-stride floor (min_moving_stride_m; the earlier named variant D).
    "cflow_dp_m10_span_rep_kfp_sf": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", measured_clearance_m=.01, twin_offset_from_span=True, clearance_repair=True, known_free=True, persistent_map=True, min_moving_stride_m=.02)),
    "cflow_dp_m10_span_rep_sf_teacher_oracle": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", measured_clearance_m=.01, twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02)),
    # B10: B9a with a larger planner measured margin (1.5 / 2 cm).
    "cflow_dp_m15_span_rep_kfp_sf": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, known_free=True, persistent_map=True, min_moving_stride_m=.02, measured_clearance_m=.015)),
    "cflow_dp_m20_span_rep_kfp_sf": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, known_free=True, persistent_map=True, min_moving_stride_m=.02, measured_clearance_m=.02)),
    # B11: B10 (1.5 cm) + clearance repair also in the terminal approach.
    "cflow_dp_m15_span_rep_kfp_sf_t": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, known_free=True, persistent_map=True)),
    "cflow_dp_m15_span_rep_sf_t_teacher_oracle": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True)),
    # B12: B11 + wider start search for the first supported corridor row (0.30 -> 0.60 m lateral).
    "cflow_dp_m15_span_rep_kfp_sf_t_w6": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, known_free=True, persistent_map=True, start_search_offset_m=.60)),
    "cflow_dp_m15_span_rep_sf_t_w6_teacher_oracle": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, start_search_offset_m=.60)),
    # B13: B12 + repair ranked along the reference midline (0.30 m ahead) instead of the goal axis.
    "cflow_dp_m15_b13": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, start_search_offset_m=.60, repair_axis="reference", known_free=True, persistent_map=True)),
    "cflow_dp_m15_b13_teacher_oracle": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, start_search_offset_m=.60, repair_axis="reference")),
    # B14: B12 + repair along the goal axis first, then along the reference midline if that fails.
    "cflow_dp_m15_b14": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, start_search_offset_m=.60, repair_axis="goal_then_reference", known_free=True, persistent_map=True)),
    "cflow_dp_m15_b14_teacher_oracle": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, start_search_offset_m=.60, repair_axis="goal_then_reference")),
    # B15: B12 with a 2 cm planner margin.  B16: B12 + look-around frames in the field history.
    "cflow_dp_m20_b12": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.02, repair_terminal=True, start_search_offset_m=.60, known_free=True, persistent_map=True)),
    "cflow_dp_m15_b16": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, start_search_offset_m=.60, known_free=True, persistent_map=True, lookaround_history=True)),
    "cflow_dp_m15_b16_teacher_oracle": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, start_search_offset_m=.60, lookaround_history=True)),
    # B17: B12 + corridor search retried at the minimum Arm2/4 span when no row fits the current span.
    "cflow_dp_m15_b17": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, start_search_offset_m=.60, corridor_min_width_retry=True, known_free=True, persistent_map=True)),
    "cflow_dp_m15_b17_teacher_oracle": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, start_search_offset_m=.60, corridor_min_width_retry=True)),
    # B18: B12 + additional smaller look-around offsets (25, 15 deg) for confined starts.
    "cflow_dp_m15_b18": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, start_search_offset_m=.60, known_free=True, persistent_map=True, lookaround_offsets_deg=(45., -45., 90., -90., 25., -25., 15., -15.))),
    # B19 sweep around B12 (implementation choices, one parameter each).
    "cflow_dp_m15_b19_look20": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, start_search_offset_m=.60, known_free=True, persistent_map=True, pursuit_lookahead_m=.20)),
    "cflow_dp_m15_b19_hist16": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, start_search_offset_m=.60, known_free=True, persistent_map=True, history_frames=16)),
    "cflow_dp_m15_b19_shift3": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, start_search_offset_m=.60, known_free=True, persistent_map=True, max_midpoint_shift_per_step_m=.03)),
    "cflow_dp_m15_b19_ang90": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, start_search_offset_m=.60, known_free=True, persistent_map=True, repair_angles_deg=(0., 10., 20., 35., 50., 70., 90.))),
    "cflow_dp_m15_b19_look20_teacher_oracle": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, start_search_offset_m=.60, pursuit_lookahead_m=.20)),
    "cflow_dp_m15_b12_goaldir": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, start_search_offset_m=.60, known_free=True, persistent_map=True)),
    "cflow_dp_m15_b21_look15": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, start_search_offset_m=.60, known_free=True, persistent_map=True, pursuit_lookahead_m=.15)),
    "cflow_dp_m15_b21_look30": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, start_search_offset_m=.60, known_free=True, persistent_map=True, pursuit_lookahead_m=.30)),
    "cflow_dp_m20_b21_look20": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.02, repair_terminal=True, start_search_offset_m=.60, known_free=True, persistent_map=True, pursuit_lookahead_m=.20)),
    "cflow_dp_m20_b21_look20_planesup": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.02, repair_terminal=True, start_search_offset_m=.60, known_free=True, persistent_map=True, pursuit_lookahead_m=.20)),  # D2 diagnostic: lock4 + motion-plane query support
    "cflow_dp_m20_b21_look20_vplane": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.02, repair_terminal=True, start_search_offset_m=.60, known_free=True, persistent_map=True, pursuit_lookahead_m=.20)),  # lock4 + virtual query-support plane 0.25 m below the camera (user rule 2026-12-06)
    "cflow_dp_m15_b21_look20_ss80": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, start_search_offset_m=.80, known_free=True, persistent_map=True, pursuit_lookahead_m=.20)),
    "cflow_dp_m20_b21_look20_teacher_oracle": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.02, repair_terminal=True, start_search_offset_m=.60, pursuit_lookahead_m=.20)),
    "cflow_dp_m20_b22_look30": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.02, repair_terminal=True, start_search_offset_m=.60, known_free=True, persistent_map=True, pursuit_lookahead_m=.30)),
    "cflow_dp_m20_b22_look25": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.02, repair_terminal=True, start_search_offset_m=.60, known_free=True, persistent_map=True, pursuit_lookahead_m=.25)),
    "cflow_dp_m25_b22_look20": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.025, repair_terminal=True, start_search_offset_m=.60, known_free=True, persistent_map=True, pursuit_lookahead_m=.20)),
    # 12-05 simplification (user request: fewer hand-written rules). S = lock4 without clearance repair (B4/B11),
    # start look-around (B5 part) and reference stride floor (B9a); keeps known-free + persistent map, 2 cm margin,
    # look20, start search 0.60 m. The other two are lock4 leave-one-out diagnostics on train+val.
    "cflow_s1_core": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, measured_clearance_m=.02, start_search_offset_m=.60, known_free=True, persistent_map=True, pursuit_lookahead_m=.20, lookaround_offsets_deg=())),
    "cflow_l4_norepair": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, min_moving_stride_m=.02, measured_clearance_m=.02, start_search_offset_m=.60, known_free=True, persistent_map=True, pursuit_lookahead_m=.20)),
    "cflow_l4_nolook": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.02, repair_terminal=True, start_search_offset_m=.60, known_free=True, persistent_map=True, pursuit_lookahead_m=.20, lookaround_offsets_deg=())),
    "cflow_l4_nofloor": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, measured_clearance_m=.02, repair_terminal=True, start_search_offset_m=.60, known_free=True, persistent_map=True, pursuit_lookahead_m=.20)),
    "cflow_l4_ss30": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.02, repair_terminal=True, start_search_offset_m=.30, known_free=True, persistent_map=True, pursuit_lookahead_m=.20)),
    "cflow_dp_m20_b21_look20_goaldir": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.02, repair_terminal=True, start_search_offset_m=.60, known_free=True, persistent_map=True, pursuit_lookahead_m=.20)),
    "cflow_dp_m15_b20": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, start_search_offset_m=.60, known_free=True, persistent_map=True, span_recovery=True)),
    "cflow_dp_m15_b20_teacher_oracle": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", twin_offset_from_span=True, clearance_repair=True, min_moving_stride_m=.02, measured_clearance_m=.015, repair_terminal=True, start_search_offset_m=.60, span_recovery=True)),
    "cflow_dp_m10_span_rep_teacher_oracle": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead", measured_clearance_m=.01, twin_offset_from_span=True, clearance_repair=True)),
    "cflow_dp_m10_span_teacher_oracle": ("chordflow", dict(corridor_search=True, arc_pairing=True,
                                                           pursuit_mode="lookahead", measured_clearance_m=.01,
                                                           twin_offset_from_span=True)),
    "cflow_dp_m10_teacher_oracle": ("chordflow", dict(corridor_search=True, arc_pairing=True, pursuit_mode="lookahead",
                                                      measured_clearance_m=.01)),
}
CONTIG_EVAL = {  # (contact clearance used by truth veto / initial / pre-roll / audit, align Arm1 to goal at start)
    **{m: (0., True) for m in CONTIG_METHODS},
    "contig_2cm": (.02, True), "hist8_c0": (0., False), "hist8_c0_m10": (0., False),
}
TWIN_METHODS.update({m: {} for m in CONTIG_METHODS})


class OracleSurfaces(ObservedSurfaces):
    """Diagnostic only: the planner sees the truth 15-25 cm scan surface everywhere."""

    def __init__(self, world):
        super().__init__(1)
        self.world = world

    def update(self, *args, **kwargs):
        return -1

    def point_clearance(self, points):
        return clearance(self.world, np.asarray(points))



def dual_config(method):
    if method in CONTIG_METHODS:
        kind, overrides = CONTIG_METHODS[method]
        base = dict(contiguous=ContiguousConfig(), history=TwinHistoryConfig(), station=TwinStationConfig(),
                    chordflow=ChordFlowConfig())[kind]
        return replace(base, **overrides)
    if method in HISTORY_METHODS:
        return replace(TwinHistoryConfig(), **HISTORY_METHODS[method])
    if method in TWIN_METHODS:
        return replace(TwinStationConfig(), **TWIN_METHODS[method])
    if method in STATION_METHODS:
        return replace(StationTrackConfig(), **STATION_METHODS[method])
    return replace(DualTrackConfig(), **DUAL_METHODS[method])
from cofl.planning.point_field import PointTeacher
from cofl.simulation.amb import AmbState, clearance_report, transition_clearance_report, wrap_angle


def load(path):
    return json.loads(Path(path).read_text())


def observation(folder):
    return (np.asarray(Image.open(folder/"000000-rgb.png").convert("RGB")),
            np.load(folder/"000000-depth.npy"),np.load(folder/"000000-valid.npy"))


@contextmanager
def renderer(meta,folder,habitat_python):
    argv=[str(habitat_python.resolve()),str(Path(matterport_worker.__file__).resolve()),"--mode","render-stream",
          "--scene",meta["source_scene"],"--output",str(folder.resolve())]
    if meta.get("scene_dataset"):
        argv.extend(["--scene-dataset",meta["scene_dataset"]])
    with (folder/"render-stream.log").open("w") as log:
        proc=subprocess.Popen(argv,stdin=subprocess.PIPE,stdout=log,stderr=subprocess.STDOUT,text=True)
        def produce(index,state,heading):
            m=meta["raster"]
            pose=dict(position_habitat=[-(state.y+m["origin_y"]),m["floor_y"]+float(meta["config"].get("camera_height",.2)),-(state.x+m["origin_x"])],
                      rotation_xyzw_habitat=[0,float(np.sin(heading/2)),0,float(np.cos(heading/2))])
            sub=f"frame-{index:04d}"; dst=folder/sub
            proc.stdin.write(json.dumps(dict(frame=sub,pose=pose))+"\n");proc.stdin.flush()
            end=time.monotonic()+90
            while not (dst/"complete").exists():
                if proc.poll() is not None:
                    raise RuntimeError(f"Habitat stream exited {proc.returncode}")
                if time.monotonic()>=end:
                    raise TimeoutError("Habitat stream frame timeout")
                time.sleep(.007)
            return dst,observation(dst)
        try:
            yield produce
        finally:
            if proc.stdin and not proc.stdin.closed:
                proc.stdin.close()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill();proc.wait()


def goal_field(state,heading,goal):
    # A spatially uniform straight-to-goal negative control.
    direction=goal-state.xy
    def sample(points):
        return np.where(mask_query(points,state,heading)[:,None],direction,np.nan)
    return sample


def episode(case,method,network,args,folder,deadline):
    world=matched_world(case)
    goal=np.asarray(case["goal"])
    meta=load(case["scene_manifest"])
    # Camera height and body band come from the scene (defaults: historical 0.20 m camera, 15-25 cm band).
    from cofl.planning.wide_streamline_guidance import set_sensing_geometry,support_plane_for
    band=(meta.get("teacher_free_source") or {}).get("band_relative_floor_m",[.15,.25])
    # Query-support plane by method name: floor (default), `_planesup` diagnostic, `_vplane` virtual plane (camera-0.25 m).
    camera=float(meta["config"].get("camera_height",.2))
    set_sensing_geometry(camera,*band,support_plane_m=support_plane_for(method,camera,band))
    is_transverse=method.startswith(("transverse","dual","station","twin")) or method in CONTIG_METHODS
    teacher_diagnostic=method.endswith("_teacher") or method in FULL_DOMAIN
    canonical=field_sampler(PointTeacher(world).solve()) if teacher_diagnostic else None
    if method in CONTIG_METHODS:
        kind=CONTIG_METHODS[method][0]
        p=dict(contiguous=ContiguousSectionPlanner,history=TwinHistoryPlanner,
               station=TwinStationPlanner,chordflow=ChordFlowPlanner)[kind](GEOMETRY,dual_config(method))
    elif method in HISTORY_METHODS:
        p=TwinHistoryPlanner(GEOMETRY,dual_config(method))
    elif method in TWIN_METHODS:
        p=TwinStationPlanner(GEOMETRY,dual_config(method))
    elif method in STATION_METHODS:
        p=StationTrackingPlanner(GEOMETRY,dual_config(method))
    elif method in DUAL_METHODS:
        p=DualEndpointTrackingPlanner(GEOMETRY,dual_config(method))
    elif is_transverse:
        if method in ("transverse_span_fit","transverse_span_fit_goal","transverse_span_fit_teacher"):
            p=TransverseSpanFitPlanner(GEOMETRY)
        elif method=="transverse_margin":
            p=TransverseMarginPlanner(GEOMETRY)
        elif method=="transverse_margin_fit":
            p=TransverseMarginFitPlanner(GEOMETRY)
        elif method=="transverse_prefix_fit":
            p=TransversePrefixFitPlanner(GEOMETRY)
        elif method=="transverse_preview_cone":
            p=TransverseConePreviewPlanner(GEOMETRY)
        elif method=="transverse_preview_cone_fit":
            p=TransverseConePreviewFitPlanner(GEOMETRY)
        elif method=="transverse_station_fit":
            p=TransverseStationFitPlanner(GEOMETRY)
        elif method=="transverse_floor_fit":
            p=TransverseConePreviewFitPlanner(GEOMETRY,SpanFitConfig(min_moving_stride_m=.02))
        elif method=="transverse_terminal_fit":
            p=TransverseConePreviewFitPlanner(GEOMETRY,SpanFitConfig(terminal_scan_extension_m=.45))
        else:
            config=TransverseConfig(min_moving_stride_m=.02 if method=="transverse_floor" else 0.)
            if method=="transverse_old_integral":
                config=replace(config,integration_method="old_synchronous")
            elif method=="transverse_old_seeds":
                config=replace(config,seed_method="old_lattice")
            p=TransverseEndpointPlanner(GEOMETRY,config)
    elif method.startswith("section"):
        p=EndpointSectionPlanner(GEOMETRY,SectionBridgeConfig(adapt_capture_speed=method!="section",
                                                          allow_retained_bridge=method=="section_retain",
                                                          cap_bridge_span_at_nominal=method=="section_capped"))
    else:
        p=WideStreamlineGuidance(GEOMETRY)
    measured=OracleSurfaces(world) if method.endswith("_teacher_oracle") else ObservedSurfaces(args.map_frames)
    known_free=method in CONTIG_METHODS and getattr(dual_config(method),"known_free",False) and \
        not method.endswith("_teacher_oracle")
    look_history=method in CONTIG_METHODS and getattr(dual_config(method),"lookaround_history",False)
    teachers={}
    def goaldir_field(state_,yaw_,frame_,goal_xy):
        # Attribution control (overnight-20261205): the same per-frame query support as the network field,
        # but every supported vector is the unit direction to this twin goal (no learned content).
        goal_xy=np.asarray(goal_xy,float)
        def sample(points):
            points=np.atleast_2d(np.asarray(points,float))
            d=goal_xy[None]-points
            d=d/np.maximum(np.linalg.norm(d,axis=1,keepdims=True),1e-9)
            return np.where(mask_query(points,state_,yaw_,frame_)[:,None],d,np.nan)
        sample.query_supported=lambda points:mask_query(np.atleast_2d(np.asarray(points,float)),state_,yaw_,frame_)
        return sample
    def teacher_field(state_,yaw_,frame_,goal_xy):
        # Privileged diagnostic: PointTeacher toward this (grid-snapped) goal, masked by the same per-frame
        # query support as the network field.
        base=teachers.get("base")
        if base is None:
            base=teachers["base"]=PointTeacher(world)
        cell=(int(np.argmin(abs(base.x-goal_xy[0]))),int(np.argmin(abs(base.y-goal_xy[1]))))
        if cell not in teachers:
            base.world=replace(world,goal_xy=(float(base.x[cell[0]]),float(base.y[cell[1]])))
            teachers[cell]=field_sampler(base.solve())
        values=teachers[cell]
        def supported(points):
            return mask_query(np.atleast_2d(points),state_,yaw_,frame_)
        def sample(points):
            points=np.atleast_2d(points)
            return np.where(supported(points)[:,None],values(points),np.nan)
        sample.query_supported=supported
        return sample
    state=AmbState(**case["initial_amb"]["state"])
    contact,align=CONTIG_EVAL.get(method,(.02,False))
    uses_history=method in HISTORY_METHODS or (method in CONTIG_METHODS and hasattr(p.config,"history_frames"))
    def score(points):
        return clearance(world,points)
    start_alignment=None
    if align:
        # Arm1 (camera, body +45 deg) toward the goal; in-place rotation checked in 5-degree steps.
        want=float(wrap_angle(np.arctan2(*(goal-state.xy)[::-1])-GEOMETRY.arm1_axis_offset_rad))
        turn=float(wrap_angle(want-state.yaw))
        n=max(1,int(np.ceil(abs(np.degrees(turn))/5.)))
        poses=[AmbState(state.x,state.y,float(state.yaw+turn*k/n),state.q) for k in range(n+1)]
        sweep=min(transition_clearance_report(GEOMETRY,a,b,score)["clearance_lower_bound_m"]
                  for a,b in zip(poses,poses[1:])) if abs(turn)>1e-9 else None
        applied=sweep is None or sweep>=contact
        start_alignment=dict(original=asdict(state),turn_rad=turn,rotation_sweep_clearance_m=sweep,applied=applied)
        if applied:
            state=AmbState(state.x,state.y,want,state.q)
    if known_free:
        from cofl.planning.known_free import KnownFreeSurfaces
        measured=KnownFreeSurfaces(10**6 if dual_config(method).persistent_map else args.map_frames,origin=state.xy)
        for pose in (poses if align and start_alignment and start_alignment["applied"] else [])+[state]:
            measured.mark_body(GEOMETRY,pose)
    states=[state];records=[];status="step_limit"
    past_frames=[]   # (state, camera yaw, RGB-D) of earlier periods, newest last
    preroll_record=[]
    retained_hint=None
    feedback_speed=None
    look_around=[]
    initial=clearance_report(GEOMETRY,state,score)["clearance_lower_bound_m"]
    if initial<contact:
        status="unsafe_initial_state"
    else:
        with renderer(meta,folder,args.habitat_python) as render:
            preroll=[]
            if uses_history and p.config.preroll_frames>0:
                back=(state.xy-goal)/np.linalg.norm(state.xy-goal)
                for k in range(1,p.config.preroll_frames+1):
                    xy=state.xy+k*p.config.preroll_step_m*back
                    past=AmbState(float(xy[0]),float(xy[1]),state.yaw,state.q)
                    # Truth used only for eligibility of the assumed approach pose.
                    if clearance_report(GEOMETRY,past,score)["clearance_lower_bound_m"]<contact:
                        break
                    preroll.append(past)
                for k,past in reversed(list(enumerate(preroll,1))):
                    past_yaw=GEOMETRY.camera_pose(past)["heading_rad"]
                    try:
                        _,past_frame=render(9000+k,past,past_yaw)
                    except (RuntimeError,OSError):
                        break
                    past_frames.append((past,past_yaw,past_frame))
                    if known_free:
                        measured.mark_body(GEOMETRY,past)
                        measured.observe_free(past_frame[1],past_frame[2],past.xy,past_yaw)
                    preroll_record.append(dict(state=asdict(past),camera_yaw=past_yaw,frame_index=9000+k))
            if known_free or look_history:
                # B5 start look-around (implementation choice): rotate in place to each offset and back, each
                # rotation sweep truth-checked like the start alignment; frames feed the measured map only.
                for j,off in enumerate(dual_config(method).lookaround_offsets_deg,1):
                    n=int(np.ceil(abs(off)/5.))
                    poses_=[AmbState(state.x,state.y,float(state.yaw+np.radians(off)*i/n),state.q) for i in range(n+1)]
                    sweep_=min(transition_clearance_report(GEOMETRY,a,b,score)["clearance_lower_bound_m"]
                               for a,b in zip(poses_,poses_[1:]))
                    item=dict(offset_deg=off,rotation_sweep_clearance_m=sweep_,used=bool(sweep_>=contact))
                    if item["used"]:
                        look=poses_[-1];look_yaw=GEOMETRY.camera_pose(look)["heading_rad"]
                        try:
                            _,look_frame=render(8000+j,look,look_yaw)
                        except (RuntimeError,OSError):
                            item["used"]=False
                        else:
                            measured.update(look_frame[1],look_frame[2],look.xy,look_yaw)
                            if known_free:
                                for pose in poses_:
                                    measured.mark_body(GEOMETRY,pose)
                            if look_history:
                                past_frames.append((look,look_yaw,look_frame))
                    look_around.append(item)
            for index in range(args.max_steps):
                if not is_transverse and datetime.now(deadline.tzinfo)>=deadline:
                    status="deadline";break
                yaw=GEOMETRY.camera_pose(state)["heading_rad"]
                row=dict(state=asdict(state),camera_yaw=yaw,timestamp_s=index*.2)
                records.append(row)
                try:
                    path,frame=render(index,state,yaw)
                except (RuntimeError,OSError) as error:
                    row["error"]=str(error);status="observation_error";break
                row["observation_directory"]=str(path)
                if np.linalg.norm(goal-state.xy)<=.10:
                    status="goal_reached";break
                row["observed_surface_cells"]=measured.update(frame[1],frame[2],state.xy,yaw)
                condition_goal=goal
                waypoint=method.endswith("_waypoint")
                if waypoint and np.linalg.norm(goal-state.xy)>.55:
                    if retained_hint is not None and (np.linalg.norm(retained_hint-state.xy)<.27
                            or (retained_hint-state.xy)@np.array([np.cos(yaw),np.sin(yaw)])<.12):
                        retained_hint=None
                    if retained_hint is None:
                        hint=measured.opening_hint(state,yaw,goal)
                        if hint:
                            retained_hint,evidence=hint
                            row["new_measured_opening"]=evidence
                    condition_goal=goal if retained_hint is None else retained_hint
                row["numeric_condition_goal"]=condition_goal.tolist()
                if method.startswith("goal"):
                    field=goal_field(state,yaw,condition_goal)
                elif method=="transverse_span_fit_goal":
                    direction=condition_goal-state.xy
                    def supported_goal(points):
                        return np.where(mask_query(points,state,yaw,frame)[:,None],direction,np.nan)
                    field=supported_goal
                elif method in CONTIG_METHODS and method.endswith("_teacher_oracle"):
                    def field(twin_goal,state=state,yaw=yaw,frame=frame):
                        return teacher_field(state,yaw,frame,twin_goal)
                elif method in CONTIG_METHODS and method.endswith("_goaldir"):
                    def field(twin_goal,state=state,yaw=yaw,frame=frame):
                        return goaldir_field(state,yaw,frame,twin_goal)
                elif method in TWIN_METHODS:
                    def field(twin_goal,state=state,yaw=yaw,frame=frame):
                        return frozen_field(network,state,yaw,frame,np.asarray(twin_goal),args.device)
                elif method in FULL_DOMAIN:
                    field=canonical
                elif teacher_diagnostic:
                    field=local_field(canonical,state,yaw,frame)
                else:
                    field=frozen_field(network,state,yaw,frame,condition_goal,args.device,
                                        allow_unobserved=method.startswith(("cone","section")) or method=="transverse_cone")
                history_kwargs={}
                if uses_history:
                    used=past_frames[::-1][:p.config.history_frames]
                    if method.endswith("_teacher_oracle"):
                        def history(twin_goal,used=used):
                            return [teacher_field(s,y,f,twin_goal) for s,y,f in used]
                    elif method.endswith("_goaldir"):
                        def history(twin_goal,used=used):
                            return [goaldir_field(s,y,f,twin_goal) for s,y,f in used]
                    else:
                        def history(twin_goal,used=used):
                            return [frozen_field(network,s,y,f,np.asarray(twin_goal),args.device) for s,y,f in used]
                    history_kwargs=dict(history=history)
                    row["history_frame_states"]=[asdict(s) for s,_,_ in used]
                    past_frames.append((state,yaw,frame))
                    del past_frames[:-p.config.history_frames]
                align=method.endswith("_align")
                retime=method.endswith("_retime") or waypoint or align
                preview=method.endswith("_preview") or retime
                proposal,target=p.plan(state,field,None if method=="cone_no_map" else measured,
                                       preview=preview,retime=retime,
                                       sensor_margin=.028 if retime else .036 if preview else .02,
                                       prefer_parallel=align,
                                       **(dict(goal=goal,feedback_speed=feedback_speed) if is_transverse else {}),
                                       **history_kwargs)
                row["plan"]=proposal
                if target is None:
                    status=proposal["status"];break
                intermediate=[AmbState(**s) for s in proposal.get("execution_substeps",[])]
                if intermediate:
                    if intermediate[-1]!=target:
                        raise ValueError("Endpoint bridge does not end at the declared command")
                    checks=[transition_clearance_report(GEOMETRY,a,b,score)
                            for a,b in zip([state]+intermediate,intermediate)]
                    row["truth_substep_sweeps"]=checks
                    check=min(checks,key=lambda q:q["clearance_lower_bound_m"])
                else:
                    check=transition_clearance_report(GEOMETRY,state,target,score)
                row["truth_sweep"]=check
                if check["clearance_lower_bound_m"]<contact:
                    status="post_selection_safety_veto";break
                row["executed_state"]=asdict(target)
                feedback_speed=float(np.linalg.norm(target.xy-state.xy)/.2)
                state=target;states.extend(intermediate or [target]);p.accept(proposal)
                if known_free:
                    for pose in intermediate or [target]:
                        measured.mark_body(GEOMETRY,pose)
            if status=="step_limit" and np.linalg.norm(goal-state.xy)<=.10:
                status="goal_reached"
    gate=plane_audit(states,case["coverage"])
    return dict(case=case["id"],house_id=case["house_id"],split=case["split"],width_bucket=case["width_bucket"],
        method=method,status=status,pass_aperture=gate["full_proxy_candidate_plane_pass"] is True,
        reached_goal=status=="goal_reached",success=status=="goal_reached" and gate["full_proxy_candidate_plane_pass"] is True,
        executed_periods=sum("executed_state" in row for row in records),final_state=asdict(state),goal_distance_m=float(np.linalg.norm(goal-state.xy)),
        records=records,gate=gate,
        preroll=preroll_record,start_alignment=start_alignment,look_around=look_around if (known_free or look_history) else None,start_state=asdict(states[0]),
        contact_clearance_m=contact)


def audit_width(cases,model,args):
    entries=[]
    legacy=args.audit_legacy
    for c in cases:
        if datetime.now(args.end.tzinfo)>=args.end:
            break
        src=legacy/c["id"]/"neural/episode.json"
        if not src.is_file():continue
        old=load(src)
        baseline=next((r for r in old["records"] if "executed_state" in r
                  and r["plan"]["decision"]!="hold_nominal"),None)
        if baseline is None:continue
        state=AmbState(**baseline["state"])
        yaw=baseline["camera_yaw"];goal=np.asarray(c["goal"])
        frame=observation(Path(baseline["observation_directory"]))
        stats={}
        for method in ("visible","cone"):
            field=frozen_field(model,state,yaw,frame,goal,args.device,allow_unobserved=method=="cone")
            plan=WideStreamlineGuidance(GEOMETRY)
            alternatives,summary=plan.candidates(state,field)
            stats[method]=summary
            stats[method]["max_connectable_seed_m"]=max((v["initial_width"] for v in alternatives),default=None)
            stats[method]["max_connected_width_m"]=max((v["target_width"] for v in alternatives),default=None)
        entries.append(dict(case=c["id"],split=c["split"],old_trigger=baseline["plan"]["decision"],
                            old_span_m=float(GEOMETRY.outer_spans(state.q)[1]),
                            legacy_state=baseline["state"],audit=stats))
        atomic_json(args.output/"width-audit.json",dict(rows=entries,
                    scope="Identical archived RGB-D and feedback states from legacy first executed shrink. Do not feed back into old rollouts. Prefix support and connector kinematics without truth, sensor obstacle screening or history."))
    for v in ("visible","cone"):
        print(v,len(entries),sum((x["audit"][v]["max_connectable_seed_m"] or 0)>.801 for x in entries),flush=True)


def main():
    ap=ArgumentParser(description=__doc__)
    ap.add_argument("--cases",type=Path,required=True)
    ap.add_argument("--output",type=Path,required=True)
    ap.add_argument("--checkpoint",type=Path,required=True)
    ap.add_argument("--split",nargs="+",required=True,choices=["train","validation","test"])
    ap.add_argument("--methods",nargs="+",choices=["visible","cone","cone_no_map","goal",
        "visible_preview","cone_preview","goal_preview","visible_retime","cone_retime","goal_retime",
        "cone_waypoint","goal_waypoint","cone_align","goal_align","section","section_slow",
        "section_retain","section_capped","transverse","transverse_old_integral",
        "transverse_old_seeds","transverse_cone","transverse_span_fit","transverse_margin",
        "transverse_margin_fit","transverse_span_fit_goal","transverse_prefix_fit",
        "transverse_teacher","transverse_span_fit_teacher","transverse_preview_cone",
        "transverse_preview_cone_fit","transverse_station_fit","transverse_floor","transverse_floor_fit",
        "transverse_terminal_fit",*DUAL_METHODS,*STATION_METHODS,*TWIN_METHODS],
        default=["visible","cone"])
    ap.add_argument("--device",default="cuda")
    ap.add_argument("--max-steps",type=int,default=180)
    ap.add_argument("--map-frames",type=int,default=18)
    ap.add_argument("--deadline",required=True)
    ap.add_argument("--habitat-python",type=Path,default=Path(".habitat/cofm/bin/python"))
    ap.add_argument("--audit-legacy",type=Path)
    ap.add_argument("--resume",action="store_true",help="Resume completed cases using the saved protocol")
    ap.add_argument("--shard",default="0/1",help="K/N: run cases K, K+N, ... in this process (summary.shardK.json); "
                    "merge the shard summaries into summary.json afterwards")
    args=ap.parse_args()
    deadline=datetime.fromisoformat(args.deadline);args.end=deadline
    if deadline.tzinfo is None or datetime.now(deadline.tzinfo)>=deadline:
        ap.error("A future timezone-aware deadline is required")
    if min(args.max_steps,args.map_frames)<1:
        ap.error("Positive bounds required")
    require_headroom(Path.cwd(),reserve_bytes=4_000_000_000)
    shard,shards=map(int,args.shard.split("/"))
    if not 0<=shard<shards:
        ap.error("--shard must be K/N with 0<=K<N")
    args.output.mkdir(parents=True,exist_ok=args.resume or shards>1)
    lock=(args.output/(".run.lock" if shards==1 else f".run.shard{shard}.lock")).open("a")
    try:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:
        ap.error(f"This output directory is already in use: {args.output}")
    import torch
    from cofl.models.cofm import CofMPolicy
    torch.set_num_threads(2)
    model=CofMPolicy.load(args.checkpoint).to(args.device).eval()
    cases=[c for c in load(args.cases)["cases"] if c["split"] in args.split]
    summary_name="summary.json"
    if shards>1:
        cases=cases[shard::shards];summary_name=f"summary.shard{shard}.json"
    if args.audit_legacy:
        audit_width(cases,model,args)
        return
    identity=dict(checkpoint_sha256=hashlib.sha256(args.checkpoint.read_bytes()).hexdigest(),
        cases_sha256=hashlib.sha256(args.cases.read_bytes()).hexdigest(),methods=args.methods,split=args.split,
        map_frames=args.map_frames,deadline=args.deadline,max_steps=args.max_steps,widths=WIDE_WIDTHS,
        safety="Measured depth hits may choose a candidate. One separate truth veto at the per-method contact limit (contig_eval; 2 cm for legacy methods, 0 under the 0-contact authorization); no oracle fallback.",
        model_scope="Current RGB-D only. Cone queries cover full forward 90 degrees including unknown or occluded locations.",
        control="Goal-only uniform straight direction, using the same measured-map selection and truth veto.")
    if any(method.startswith("transverse") for method in args.methods):
        identity.update(transverse_config=asdict(TransverseConfig()),
            transverse_policy_scope="Depth-supported cone by default; transverse_cone includes occluded cone queries.",
            transverse_source_sha256=hashlib.sha256(Path("src/cofl/planning/transverse_endpoint_flow.py").read_bytes()).hexdigest(),
            minimum_clearance_m=.02)
    if any(method in ("transverse_span_fit","transverse_span_fit_goal","transverse_margin","transverse_margin_fit",
                      "transverse_prefix_fit","transverse_span_fit_teacher","transverse_preview_cone",
                      "transverse_preview_cone_fit","transverse_station_fit","transverse_floor","transverse_floor_fit",
                      "transverse_terminal_fit")
           for method in args.methods):
        identity.update(span_fit_config=asdict(SpanFitConfig()),seed_margin_config=asdict(SeedMarginConfig()),
            flow_prefix_config=asdict(FlowPrefixConfig()),
            diagnostic_stride_floor_m=.02,
            diagnostic_terminal_scan_extension_m=.45,
            variant_source_sha256={name:hashlib.sha256(Path(f"src/cofl/planning/{name}.py").read_bytes()).hexdigest()
                for name in ("transverse_span_fit","transverse_seed_margin")})
    if any(method in DUAL_METHODS or method in STATION_METHODS or method in TWIN_METHODS for method in args.methods):
        identity.update(dual_configs={m:asdict(dual_config(m)) for m in args.methods
                                      if m in DUAL_METHODS or m in STATION_METHODS or m in TWIN_METHODS},
            dual_source_sha256=hashlib.sha256(Path("src/cofl/planning/dual_endpoint_tracking.py").read_bytes()).hexdigest(),
            contiguous_source_sha256=hashlib.sha256(Path("src/cofl/planning/contiguous_section.py").read_bytes()).hexdigest(),
            contig_eval={m:dict(contact_clearance_m=CONTIG_EVAL[m][0],start_align=CONTIG_EVAL[m][1])
                         for m in args.methods if m in CONTIG_METHODS})
    protocol=args.output/"protocol.json"
    if args.resume and protocol.exists():
        if load(protocol)!=json.loads(json.dumps(identity)):
            raise SystemExit("Resume protocol differs from the saved protocol")
    else:
        atomic_json(protocol,identity)
    rows=[]
    for case in cases:
        # Each case is bounded, with headroom checked again before starting it.
        if len(rows)%10==0:
            require_headroom(Path.cwd(),reserve_bytes=4_000_000_000)
        for method in args.methods:
            if datetime.now(deadline.tzinfo)>=deadline:
                return
            folder=args.output/case["id"]/method;folder.mkdir(parents=True)
            previous=folder/"episode.json"
            if args.resume and previous.exists():
                value=load(previous)
            else:
                if args.resume and any(folder.iterdir()):
                    folder.rename(folder.with_name(f"{method}-interrupted-{time.time_ns()}"))
                    folder.mkdir()
                try:
                    value=episode(case,method,model,args,folder,deadline)
                except (ValueError,RuntimeError,OSError) as e:
                    value=dict(case=case["id"],split=case["split"],method=method,status="execution_error",
                               error=str(e),records=[])
                atomic_json(previous,value)
            row={k:v for k,v in value.items() if k not in ("records","gate")}
            rows.append(row)
            counts=Counter(f'{r["method"]}:{r["status"]}' for r in rows)
            atomic_json(args.output/summary_name,dict(rows=rows,complete=len(rows)==len(cases)*len(args.methods),
                expected=len(cases)*len(args.methods),counts=counts))
            print(json.dumps(row),flush=True)


if __name__=="__main__":
    main()
