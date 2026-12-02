/*
 * @file vqf.h
 * @brief VQF (Versatile Quaternion Filter) C99 移植, 6D 模式(陀螺仪 + 加速度计)。
 *
 * 算法来源: D. Laidig, T. Seel. "VQF: Highly accurate IMU orientation estimation
 * with bias estimation and magnetic disturbance rejection" (2023).
 * 本移植以官方 C++ 参考实现 (github.com/dlaidig/vqf) 为基准, 保留运动零偏估计与
 * 静止零偏估计, 去掉磁力计(6D 模式, yaw 由陀螺仪积分得到)。
 *
 * 输入单位:
 *   - gyr: rad/s
 *   - acc: m/s^2 (静止检测阈值 restThAcc 以 m/s^2 为量纲)
 *
 * 输出四元数为 w,x,y,z。
 */

#ifndef VQF_H
#define VQF_H

#include "Define.h"


#ifdef __cplusplus
extern "C" {
#endif

/* 主计算用 float, Butterworth 滤波器状态用 double(参考实现要求, 避免数值问题) */
typedef float  vqf_real_t;
typedef double vqf_double_t;

typedef struct {
    /* 加速度计低通时间常数 (s), 默认 3.0。越小越信任加速度计 */
    vqf_real_t tauAcc;
    /* 磁力计更新时间常数 (s), 6D 模式不使用, 保留 */
    vqf_real_t tauMag;
    uint8_t motionBiasEstEnabled;    /* 运动过程中估计陀螺零偏 */
    uint8_t restBiasEstEnabled;      /* 静止检测与静止零偏估计 */
    vqf_real_t biasSigmaInit;        /* 初始零偏不确定度 (deg/s) */
    vqf_real_t biasForgettingTime;   /* 零偏估计遗忘时间 (s) */
    vqf_real_t biasClip;             /* 零偏最大幅值 (deg/s) */
    vqf_real_t biasSigmaMotion;      /* 运动零偏收敛不确定度 (deg/s) */
    vqf_real_t biasVerticalForgettingFactor;
    vqf_real_t biasSigmaRest;        /* 静止零偏收敛不确定度 (deg/s) */
    vqf_real_t restMinT;             /* 静止检测时间阈值 (s) */
    vqf_real_t restFilterTau;        /* 静止检测低通时间常数 (s) */
    vqf_real_t restThGyr;            /* 静止检测角速度阈值 (deg/s) */
    vqf_real_t restThAcc;            /* 静止检测加速度阈值 (m/s^2) */
} VqfParams;

typedef struct {
    vqf_real_t gyrTs;
    vqf_real_t accTs;
    vqf_double_t accLpB[3];
    vqf_double_t accLpA[2];
    vqf_real_t biasP0;
    vqf_real_t biasV;
    vqf_real_t biasMotionW;
    vqf_real_t biasVerticalW;
    vqf_real_t biasRestW;
    vqf_double_t restGyrLpB[3];
    vqf_double_t restGyrLpA[2];
    vqf_double_t restAccLpB[3];
    vqf_double_t restAccLpA[2];
} VqfCoeffs;

typedef struct {
    vqf_real_t gyrQuat[4];
    vqf_real_t accQuat[4];
    vqf_real_t delta;               /* 6D 模式下恒为 0 */
    uint8_t restDetected;
    vqf_real_t lastAccLp[3];
    vqf_double_t accLpState[6];
    vqf_real_t lastAccCorrAngularRate;
    vqf_real_t bias[3];
    vqf_real_t biasP[9];
    vqf_double_t motionBiasEstRLpState[18];
    vqf_double_t motionBiasEstBiasLpState[4];
    vqf_real_t restLastSquaredDeviations[2];
    vqf_real_t restT;
    vqf_real_t restLastGyrLp[3];
    vqf_double_t restGyrLpState[6];
    vqf_real_t restLastAccLp[3];
    vqf_double_t restAccLpState[6];
} VqfState;

typedef struct {
    VqfParams params;
    VqfCoeffs coeffs;
    VqfState  state;
} Vqf;

/* 初始化 (6D 模式)。gyrTs/accTs 为采样周期, 单位 s */
void  Vqf_Init(Vqf *vqf, vqf_real_t gyrTs, vqf_real_t accTs);
/* 重置滤波状态 */
void  Vqf_Reset(Vqf *vqf);
/* 运行时修改加速度计时间常数 */
void  Vqf_SetTauAcc(Vqf *vqf, vqf_real_t tauAcc);
/* 输入角速度 (rad/s) */
void  Vqf_UpdateGyr(Vqf *vqf, const vqf_real_t gyr[3]);
/* 输入加速度 (m/s^2) */
void  Vqf_UpdateAcc(Vqf *vqf, const vqf_real_t acc[3]);
/* 输出 6D 姿态四元数 w,x,y,z */
void  Vqf_GetQuat6D(const Vqf *vqf, vqf_real_t out[4]);
/* 输出纯陀螺积分四元数 w,x,y,z */
void  Vqf_GetQuat3D(const Vqf *vqf, vqf_real_t out[4]);
/* 输出估计的陀螺零偏 (rad/s), 返回当前不确定度 (rad/s) */
vqf_real_t Vqf_GetBiasEstimate(const Vqf *vqf, vqf_real_t out[3]);
/* 返回是否检测到静止 */
uint8_t Vqf_GetRestDetected(const Vqf *vqf);

#ifdef __cplusplus
}
#endif

#endif /* VQF_H */