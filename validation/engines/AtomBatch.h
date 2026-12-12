#pragma once
#include <stdint.h>

// Single-thread diagnostic executable. n and aux count the work described by the two unit strings.
#define BATCH_OPERATIONS(X) \
 X(kGaps,"k_save_gap_poses","body_pose","old_patch") \
 X(kProxies,"k_update_shapes","proxy","body") \
 X(kBroad,"k_update_candidates","proxy","eligible_pair") \
 X(kTree,"k_repair_candidate_tree","placed_proxy","neighbor_pair") \
 X(kFilter,"k_build_pair_filters","joint","old_patch") \
 X(kKeys,"k_candidate_loop","candidate","raw_pair_output") \
 X(kApart,"k_commit_separations","saved_certificate","fresh_certificate") \
 X(kBodies,"k_prepare_bodies","body","moving_body") \
 X(kJoints,"k_prepare_joints","joint","body") \
 X(kRows,"k_prepare_contacts","prepared_patch","prepared_row") \
 X(kColor,"k_color_and_order","recolored_patch","rebuilt_batch") \
 X(kPack,"k_pack_constraints","prepared_patch","wide_patch") \
 X(kVel,"k_integrate_velocity","dynamic_body","substep") \
 X(kWarm,"k_warm_start","geometric_row","patch") \
 X(kPush,"k_push","geometric_row","patch") \
 X(kMotion,"k_integrate_position","moving_body","substep") \
 X(kRelax,"k_relax","geometric_row","patch") \
 X(kBounce,"k_restitution","geometric_row_pass","patch_pass") \
 X(kUnpack,"k_gather_packet_impulses","wide_patch","packet") \
 X(kStore,"k_store_impulses","patch","geometric_row") \
 X(kPublish,"k_publish_bodies","moving_body","restricted_body") \
 X(kCcd,"k_finish_motion","dynamic_body","swept_body") \
 X(bPairs,"b_update_pairs","marked_leaf_at_step_entry","all_proxy") \
 X(bSeeds,"b_generate_candidate_pairs","moved_dynamic_sibling_pair","cross_tree_seed") \
 X(bCreate,"b_sort_create_contacts","new_candidate_key","created_contact_call") \
 X(bRebuild,"b_rebuild_trees","rebuilt_leaf_or_subtree","inspected_tree") \
 X(bCollide,"b_collide_contact_indices","awake_contact","originally_touching") \
 X(bRoutes,"b_collide_task","awake_contact","originally_touching") \
 X(bState,"b_apply_contact_state","changed_contact","bitset_word") \
 X(bSetup,"b_setup_solver_graph","prepared_patch","wide_packet") \
 X(bRows,"b_prepare_constraints","prepared_patch","geometric_row") \
 X(bVel,"b_integrate_velocity","awake_body","substep") \
 X(bWarm,"b_warm_start","geometric_row","patch") \
 X(bPush,"b_push","geometric_row_pass","patch_pass") \
 X(bMotion,"b_integrate_position","awake_body","substep") \
 X(bRelax,"b_relax","geometric_row_pass","patch_pass") \
 X(bBounce,"b_restitution","geometric_row_pass","patch_pass") \
 X(bStore,"b_store_impulses","patch","geometric_row") \
 X(bTransforms,"b_transform_plan_and_release","awake_body","island") \
 X(bPublish,"b_finalize_bodies","awake_body","ordinary_shape_aabb") \
 X(bCcd,"b_solve_continuous","fast_body","visited_fast_shape") \
 X(bRefit,"b_refit_trees","visited_node_pair","refitted_internal_node")

#ifdef __cplusplus
extern "C" {
#endif
#define BATCH_ENUM(k,name,n,aux) k,
enum BatchId { BATCH_OPERATIONS(BATCH_ENUM) batchCount };
#undef BATCH_ENUM
extern uint64_t batchN[batchCount], batchAux[batchCount], batchCalls[batchCount];
void batchBeginFrame(void);
void batchEndFrame(void);
void batchClose(void);
void batchEnter(enum BatchId id);
void batchLeave(enum BatchId id);
void batchInvalid(const char* what);
#ifdef __cplusplus
}
#endif
