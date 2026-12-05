/* mb_proto: the laptop-to-robot protocol, over one TCP connection.
 *
 *   request   [cmd u8][len u32 LE][payload]
 *   response  [status u8][len u32 LE][payload]
 *
 * microbot/robot.py mirrors these numbers; tests/test_proto.py checks they match.
 */
#ifndef MB_PROTO_H
#define MB_PROTO_H

#define MB_FW_MAJOR 1
#define MB_FW_MINOR 0
#define MB_TCP_PORT 3333

/* commands */
#define MB_CMD_PING 1   /* -> status struct, MB_STATUS_SIZE bytes */
#define MB_CMD_LOAD 2   /* payload: policy blob */
#define MB_CMD_RUN 3    /* payload: duration_ms u32 (0 = until STOP), period_ms u16 */
#define MB_CMD_STOP 4
#define MB_CMD_FRAME 5  /* -> w*h gray bytes from the camera */
#define MB_CMD_SNAP 6   /* -> camera frame, then features f32[], then outputs f32[] for that frame */
#define MB_CMD_INFER 7  /* payload: w*h gray bytes -> features f32[], outputs f32[] */
#define MB_CMD_DRIVE 8  /* payload: duration_ms u16, then one int8 per motor */
#define MB_CMD_LOG 9    /* -> n_steps u16, n_out u8, then n_steps*n_out int8 from the last run */
#define MB_CMD_SAVE 10  /* store the loaded policy in flash */

/* status codes */
#define MB_ST_OK 0
#define MB_ST_UNKNOWN 1    /* unknown command */
#define MB_ST_BAD_ARG 2    /* payload has the wrong size or values */
#define MB_ST_BAD_POLICY 3 /* mb_load failed; payload is its one-byte code */
#define MB_ST_NO_POLICY 4
#define MB_ST_BUSY 5       /* not allowed while an episode is running */
#define MB_ST_CAMERA 6     /* frame capture failed */
#define MB_ST_FRAME_SIZE 7 /* policy frame size differs from the camera's */
#define MB_ST_TOO_BIG 8
#define MB_ST_FLASH 9      /* writing the policy to flash failed */

/* PING payload, little-endian, packed by hand:
 *   fw_major u8, fw_minor u8, frame_w u16, frame_h u16,
 *   policy_loaded u8, running u8, n_out u8, reserved u8,
 *   steps u32, mean_step_us u32, max_step_us u32, free_heap u32, camera_failures u32 */
#define MB_STATUS_SIZE 30

#define MB_LOG_MAX 1024 /* control steps kept from the last run */

#endif
