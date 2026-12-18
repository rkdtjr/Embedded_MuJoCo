/*
 * sim_bridge.c : main 브랜치 제어기(shadowless_control.c)를 MuJoCo 시뮬레이터에 붙이는 다리
 *
 * 표준 입력으로 한 줄씩 받아 한 줄씩 답한다.
 *   S t q1 q2 q3 q4 valid  wx wy wz  ax ay az  p0x p0y p0z ... p4x p4y p4z
 *     t      : 시뮬 시간(s)
 *     q1..q4 : 시뮬 램프의 현재 관절각(도, main과 같은 부호)
 *     valid  : 손이 있으면 1
 *     w      : 작업점(엄지 끝과 검지 끝의 중점) 월드 좌표(m)
 *     a      : 손에서 계산한 조명축(월드 단위벡터, main의 radial_thumb_axis와 같은 식)
 *     p0..p4 : 손바닥 점 0,5,9,13,17 월드 좌표(m)
 *   R        : 제어기 초기화
 * 답: A a1 a2 a3 a4 seen tx ty dist_mm
 *
 * 헤드 카메라 투영은 제어기와 같은 FK(sl_forward_kinematics, camera_yaw 180)로 한다.
 * 실제 Python이 보내는 관측과 같은 값(목표 픽셀, 손바닥 거리, 잘림, 조명축)을 만들어 넣는다.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "shadowless_control.h"

#define W 640
#define H 480
#define FOVY_DEG 41.0

static void cam_from_world(const SlKinematics *fk, const double p[3], double out[3]) {
    double d[3] = { p[0] - fk->p_camera[0], p[1] - fk->p_camera[1], p[2] - fk->p_camera[2] };
    const double *R = fk->R_world_cam;           /* row-major, 열이 카메라 축 */
    for (int i = 0; i < 3; i++)
        out[i] = R[0 * 3 + i] * d[0] + R[1 * 3 + i] * d[1] + R[2 * 3 + i] * d[2];
}

static int project(const double c[3], double focal, double *u, double *v) {
    if (c[2] < 0.02) return 0;
    *u = focal * c[0] / c[2] + W * 0.5;
    *v = focal * c[1] / c[2] + H * 0.5;
    return *u >= 0 && *u < W && *v >= 0 && *v < H;
}

int main(void) {
    SlControllerConfig cfg = sl_default_config();
    SlController ctrl;
    sl_controller_init(&ctrl, &cfg);
    const double focal = H / (2.0 * tan(FOVY_DEG * 0.5 * M_PI / 180.0));
    char line[2048];
    setvbuf(stdout, NULL, _IOFBF, 4096);

    while (fgets(line, sizeof line, stdin)) {
        if (line[0] == 'R') {
            sl_controller_init(&ctrl, &cfg);
            printf("A 0 0 0 0 0 0 0 0\n");
            fflush(stdout);
            continue;
        }
        if (line[0] != 'S') continue;
        double t, q[4], w[3], a[3], palm[5][3];
        int valid = 0;
        int n = sscanf(line + 1, "%lf %lf %lf %lf %lf %d %lf %lf %lf %lf %lf %lf"
                       " %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf",
                       &t, &q[0], &q[1], &q[2], &q[3], &valid, &w[0], &w[1], &w[2], &a[0], &a[1], &a[2],
                       &palm[0][0], &palm[0][1], &palm[0][2], &palm[1][0], &palm[1][1], &palm[1][2],
                       &palm[2][0], &palm[2][1], &palm[2][2], &palm[3][0], &palm[3][1], &palm[3][2],
                       &palm[4][0], &palm[4][1], &palm[4][2]);
        if (n < 6) continue;
        if (n != 27) valid = 0;

        double qr[4];
        for (int i = 0; i < 4; i++) qr[i] = q[i] * M_PI / 180.0;
        SlKinematics fk;
        sl_forward_kinematics(qr, cfg.camera_yaw_deg, &fk);

        SlObservation obs;
        memset(&obs, 0, sizeof obs);
        obs.width = W;
        obs.height = H;
        if (valid) {
            double c[3], u = -1.0, v = -1.0;
            cam_from_world(&fk, w, c);
            obs.valid = project(c, focal, &u, &v);
            obs.target_x = u;
            obs.target_y = v;
            int in_view = 0;
            double zsum = 0.0;
            for (int k = 0; k < 5; k++) {
                double pc[3], pu, pv;
                cam_from_world(&fk, palm[k], pc);
                in_view += project(pc, focal, &pu, &pv);
                zsum += pc[2];
            }
            obs.has_distance = zsum > 0.0;
            obs.raw_distance_mm = zsum / 5.0 * 1000.0;     /* 손바닥 광학 깊이 */
            obs.palm_cropped = in_view < 4;
            double an = sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
            if (an > 1e-6) {
                const double *R = fk.R_world_cam;
                for (int i = 0; i < 3; i++)
                    obs.axis_cam[i] = (R[0 * 3 + i] * a[0] + R[1 * 3 + i] * a[1] + R[2 * 3 + i] * a[2]) / an;
                obs.has_axis_cam = true;
            }
        }
        double out[4];
        sl_controller_step(&ctrl, &obs, t, out);
        printf("A %.4f %.4f %.4f %.4f %d %.1f %.1f %.1f\n", out[0], out[1], out[2], out[3],
               obs.valid ? 1 : 0, obs.valid ? obs.target_x : -1.0, obs.valid ? obs.target_y : -1.0,
               ctrl.has_distance_mm ? ctrl.distance_mm : -1.0);
        fflush(stdout);
    }
    return 0;
}
