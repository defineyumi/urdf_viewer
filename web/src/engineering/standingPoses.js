/**
 * Default standing joint angles per robot (ported from src/robot_profiles.py).
 */

const UNITREE_STAND = {
    FL_hip_joint: 0.1, RL_hip_joint: 0.1, FR_hip_joint: -0.1, RR_hip_joint: -0.1,
    FL_thigh_joint: 0.8, RL_thigh_joint: 1.0, FR_thigh_joint: 0.8, RR_thigh_joint: 1.0,
    FL_calf_joint: -1.5, RL_calf_joint: -1.5, FR_calf_joint: -1.5, RR_calf_joint: -1.5
};

const LITE3_STAND = {
    FL_HipX_joint: 0.0, HL_HipX_joint: 0.0, FR_HipX_joint: 0.0, HR_HipX_joint: 0.0,
    FL_HipY_joint: -0.8, HL_HipY_joint: -0.8, FR_HipY_joint: -0.8, HR_HipY_joint: -0.8,
    FL_Knee_joint: 1.6, HL_Knee_joint: 1.6, FR_Knee_joint: 1.6, HR_Knee_joint: 1.6
};

const ANYMAL_STAND = {
    LF_HAA: 0.03, LH_HAA: 0.03, RF_HAA: -0.03, RH_HAA: -0.03,
    LF_HFE: 0.4, LH_HFE: -0.4, RF_HFE: 0.4, RH_HFE: -0.4,
    LF_KFE: -0.8, LH_KFE: 0.8, RF_KFE: -0.8, RH_KFE: 0.8
};

export const STANDING_POSES_BY_NAME = {
    Lite3: LITE3_STAND,
    X30: {
        FL_HipX_joint: 0.0, HL_HipX_joint: 0.0, FR_HipX_joint: 0.0, HR_HipX_joint: 0.0,
        FL_HipY_joint: -0.6, HL_HipY_joint: -0.6, FR_HipY_joint: -0.6, HR_HipY_joint: -0.6,
        FL_Knee_joint: 1.3, HL_Knee_joint: 1.3, FR_Knee_joint: 1.3, HR_Knee_joint: 1.3
    },
    go1_description: { ...UNITREE_STAND },
    a1_description: { ...UNITREE_STAND },
    aliengo: {
        FL_hip_joint: 0.0, RL_hip_joint: 0.0, FR_hip_joint: 0.0, RR_hip_joint: 0.0,
        FL_thigh_joint: 0.8, RL_thigh_joint: 0.8, FR_thigh_joint: 0.8, RR_thigh_joint: 0.8,
        FL_calf_joint: -1.5, RL_calf_joint: -1.5, FR_calf_joint: -1.5, RR_calf_joint: -1.5
    },
    anymal: { ...ANYMAL_STAND },
    M20: {
        fl_hipx_joint: 0.0, fr_hipx_joint: 0.0, hl_hipx_joint: 0.0, hr_hipx_joint: 0.0,
        fl_hipy_joint: -0.8, fr_hipy_joint: -0.8, hl_hipy_joint: -0.8, hr_hipy_joint: -0.8,
        fl_knee_joint: 1.6, fr_knee_joint: 1.6, hl_knee_joint: 1.6, hr_knee_joint: 1.6,
        fl_wheel_joint: 0.0, fr_wheel_joint: 0.0, hl_wheel_joint: 0.0, hr_wheel_joint: 0.0
    },
    X30_upper: {},
    Cassie: {}
};

export function getStandingPose(robotName, urdfPath = '') {
    const lower = String(urdfPath || '').toLowerCase();
    if (lower.includes('lite3_old') || lower.includes('/lite3/')) return { ...LITE3_STAND };
    if (lower.includes('cassie')) {
        return {
            hip_abduction_left: 0.1, hip_rotation_left: 0.0, hip_flexion_left: 1.0,
            thigh_joint_left: -1.8, ankle_joint_left: 1.57, toe_joint_left: -1.57,
            hip_abduction_right: -0.1, hip_rotation_right: 0.0, hip_flexion_right: 1.0,
            thigh_joint_right: -1.8, ankle_joint_right: 1.57, toe_joint_right: -1.57
        };
    }
    if (lower.includes('anymal_c') || lower.includes('anymal_b') || lower.includes('anymal')) return { ...ANYMAL_STAND };
    if (lower.includes('/go1/') || lower.includes('/a1/')) return { ...UNITREE_STAND };
    if (lower.includes('/x30/')) return { ...STANDING_POSES_BY_NAME.X30 };
    if (lower.includes('/m20/')) return { ...STANDING_POSES_BY_NAME.M20 };
    if (lower.includes('/aliengo/')) return { ...STANDING_POSES_BY_NAME.aliengo };
    if (robotName && STANDING_POSES_BY_NAME[robotName]) return { ...STANDING_POSES_BY_NAME[robotName] };
    return {};
}
