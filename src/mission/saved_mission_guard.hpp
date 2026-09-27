#ifndef SAVED_MISSION_GUARD_H_
#define SAVED_MISSION_GUARD_H_

/**
 * @brief pure decision helper for cloud "saved task" mission uploads
 * (TASK-P1F-03). Primitives only - this header (and its unit test) does
 * not need the MAVLink SDK or any module state.
 *
 * Saved cloud tasks (9001-9004) are replayed by the comm server, so the
 * delivered UploadWayPoints / Upload_DE_Mission arrives with
 * m_is_system == true and skips the permission check. The mission must
 * only be applied when it is safe: vehicle on the ground and no DE plan
 * already active.
 */

namespace de
{
namespace fcb
{
namespace mission
{

/**
 * @brief returns true when an UploadWayPoints (1046) / Upload_DE_Mission
 *  (1075) message may replace the FC mission.
 *
 * A GCS-sent upload (is_system == false) goes through the normal
 * permission check and is never blocked here. A task-delivered upload
 * (is_system == true) is applied only when the vehicle is disarmed, not
 * flying, and no DE plan is active in the FC.
 *
 * @param is_system      sender is the comm server (saved-task delivery)
 * @param armed          vehicle armed state
 * @param flying         vehicle flying state
 * @param de_plan_active a DE plan was uploaded and accepted by the FC
 * @param v2_active      a Phase-2 package owns the FC mission (P2-04)
 */
inline bool shouldApplySavedMission (const bool is_system,
                                     const bool armed,
                                     const bool flying,
                                     const bool de_plan_active,
                                     const bool v2_active)
{
    if (is_system == false) return true;        // normal GCS upload path
    if (armed || flying) return false;          // never swap the mission in flight
    if (de_plan_active) return false;           // an uploaded DE plan is running
    if (v2_active) return false;                // a v2 package owns the mission

    return true;
}

}
}
}

#endif
