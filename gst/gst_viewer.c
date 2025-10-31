/*
 * gst_viewer.c — THETA UVC H.264 viewer/loopback (CLI-selectable device)
 *
 * Build example:
 *   gcc -O2 -o gst_viewer gst_viewer.c -lpthread \
 *       `pkg-config --cflags --libs gstreamer-1.0 gstreamer-app-1.0` \
 *       -luvc
 *
 * Note: requires thetauvc.h/thetauvc.c from libuvc-theta-sample project.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <unistd.h>

#include <gst/gst.h>
#include <gst/app/gstappsrc.h>

#include <libuvc/libuvc.h>
#include "thetauvc.h"

#define MAX_PIPELINE_LEN   1024
#define MAX_PIPE_PROC_LEN   512

/* ------------------------------- GStreamer side ---------------------------- */

struct gst_src {
  GstElement *pipeline;
  GstElement *appsrc;
  GstBus     *bus;

  /* timing info propagated from UVC ctrl (for reference) */
  uint32_t    dwFrameInterval;   /* 100ns unit in UVC */
  uint32_t    dwClockFrequency;
};

static struct gst_src src;

/* Simple bus handler: print ERROR/EOS and quit main loop */
static gboolean
on_bus_msg(GstBus *bus, GstMessage *message, gpointer user_data)
{
  (void)bus; (void)user_data;
  GError *err = NULL;
  gchar *dbg = NULL;

  switch (GST_MESSAGE_TYPE(message)) {
    case GST_MESSAGE_ERROR:
      gst_message_parse_error(message, &err, &dbg);
      fprintf(stderr, "GStreamer ERROR: %s\n", err->message);
      if (dbg) fprintf(stderr, "debug: %s\n", dbg);
      g_clear_error(&err);
      g_free(dbg);
      gst_element_set_state(src.pipeline, GST_STATE_NULL);
      break;

    case GST_MESSAGE_EOS:
      fprintf(stderr, "GStreamer: EOS\n");
      gst_element_set_state(src.pipeline, GST_STATE_NULL);
      break;

    default:
      break;
  }
  return TRUE;
}

/* appsrc pipeline initializer */
static gboolean
gst_src_init(int *argc, char ***argv, const char *pipe_proc)
{
  char pipeline_str[MAX_PIPELINE_LEN];

  /* appsrc live + timestamp by GStreamer + leaky queues + configurable tail */
  snprintf(pipeline_str, sizeof(pipeline_str),
           "appsrc name=ap is-live=true format=time do-timestamp=true "
           "! queue max-size-buffers=30 max-size-bytes=0 max-size-time=0 leaky=downstream "
           "! h264parse config-interval=-1 "
           "! queue max-size-buffers=30 max-size-bytes=0 max-size-time=0 leaky=downstream "
           "! %s", pipe_proc);

  gst_init(argc, argv);

  src.pipeline = gst_parse_launch(pipeline_str, NULL);
  if (!src.pipeline) {
    fprintf(stderr, "failed to create pipeline\n");
    return FALSE;
  }

  src.bus = gst_element_get_bus(src.pipeline);
  gst_bus_add_watch(src.bus, on_bus_msg, NULL);

  src.appsrc = gst_bin_get_by_name(GST_BIN(src.pipeline), "ap");
  if (!src.appsrc) {
    fprintf(stderr, "failed to get appsrc\n");
    return FALSE;
  }

  /* also configure from C-side (harmless duplication with pipeline string) */
  g_object_set(src.appsrc,
               "is-live", TRUE,
               "block", FALSE,
               "format", GST_FORMAT_TIME,
               NULL);

  /* caps: Annex-B byte-stream, AU alignment, nominal framerate */
  GstCaps *caps = gst_caps_new_simple("video/x-h264",
      "stream-format", G_TYPE_STRING, "byte-stream",
      "alignment",     G_TYPE_STRING, "au",
      "framerate",     GST_TYPE_FRACTION, 30000, 1001,
      "profile",       G_TYPE_STRING, "constrained-baseline",
      NULL);
  gst_app_src_set_caps(GST_APP_SRC(src.appsrc), caps);
  gst_caps_unref(caps);

  return TRUE;
}

/* ------------------------------- UVC callback ----------------------------- */

static void
cb(uvc_frame_t *frame, void *ptr)
{
  (void)ptr;

  if (!frame || !frame->data || frame->data_bytes == 0) {
    return;
  }

  /* Allocate buffer and copy bitstream */
  GstBuffer *buffer = gst_buffer_new_allocate(NULL, frame->data_bytes, NULL);

  GstMapInfo map;
  gst_buffer_map(buffer, &map, GST_MAP_WRITE);
  memcpy(map.data, frame->data, frame->data_bytes);
  gst_buffer_unmap(buffer, &map);

  /* Do NOT set PTS/DTS/DURATION when appsrc.do-timestamp=true */
  GST_BUFFER_OFFSET(buffer) = frame->sequence;

  /* Push to appsrc; on backpressure, it may drop downstream (leaky queues) */
  GstFlowReturn ret = gst_app_src_push_buffer(GST_APP_SRC(src.appsrc), buffer);
  if (ret != GST_FLOW_OK) {
    /* drop or error; nothing more to do here */
  }
}

/* ------------------------------- Helpers ---------------------------------- */

static void *
keywait(void *arg)
{
  (void)arg;
  fprintf(stderr, "start, hit any key to stop\n");
  (void)getchar();
  gst_element_send_event(src.pipeline, gst_event_new_eos());
  return NULL;
}

static void
print_usage(const char *prog)
{
  fprintf(stderr,
    "Usage: %s [--format {4K|2K}] [--index N | --serial SERIAL] [--list] [--v4l2 /dev/videoX]\n"
    "       %s gst_loopback [--v4l2 /dev/videoX] [--format {4K|2K}] [--index N | --serial SERIAL]\n"
    "Options:\n"
    "  --format {4K|2K}   : live 解像度を選択 (デフォルト: 4K)\n"
    "  --index N          : 列挙順でデバイス選択 (デフォルト: 0)\n"
    "  --serial SERIAL    : シリアル番号でデバイス選択\n"
    "  --list, -l         : 接続中 THETA 一覧を表示して終了\n"
    "  --v4l2 /dev/videoX : gst_loopback の出力V4L2デバイス (デフォルト: /dev/video0)\n"
    "  --help             : このヘルプ\n",
    prog, prog);
}

/* find by serial with ref hold so the device survives list free */
static uvc_error_t
find_device_by_serial(uvc_context_t *ctx, uvc_device_t **out, const char *serial)
{
  uvc_device_t **devlist = NULL;
  uvc_error_t res = thetauvc_find_devices(ctx, &devlist);
  if (res != UVC_SUCCESS) return res;

  for (int i = 0; devlist[i] != NULL; i++) {
    uvc_device_descriptor_t *desc = NULL;
    if (uvc_get_device_descriptor(devlist[i], &desc) == UVC_SUCCESS) {
      if (desc->serialNumber && strcmp(desc->serialNumber, serial) == 0) {
        *out = devlist[i];
        uvc_ref_device(*out);  /* keep after list free */
        uvc_free_device_descriptor(desc);
        uvc_free_device_list(devlist, 1);
        return UVC_SUCCESS;
      }
      uvc_free_device_descriptor(desc);
    }
  }
  uvc_free_device_list(devlist, 1);
  return UVC_ERROR_NO_DEVICE;
}

/* ------------------------------- main ------------------------------------- */

int
main(int argc, char **argv)
{
  uvc_context_t *ctx = NULL;
  uvc_device_t  *dev = NULL;
  uvc_device_t **devlist = NULL;
  uvc_device_handle_t *devh = NULL;
  uvc_stream_ctrl_t ctrl;
  uvc_error_t res;
  pthread_t thr;

  char *cmd_name = strrchr(argv[0], '/');
  cmd_name = cmd_name ? (cmd_name + 1) : argv[0];

  /* CLI options */
  const char *opt_serial = NULL;
  int         opt_index  = -1;           /* -1 = not set; default later to 0 */
  const char *opt_format = "4K";         /* default */
  int         list_only  = 0;
  const char *opt_v4l2   = "/dev/video0";

  /* parse argv */
  for (int i = 1; i < argc; i++) {
    if (!strcmp(argv[i], "--help")) {
      print_usage(cmd_name);
      return 0;
    } else if (!strcmp(argv[i], "--list") || !strcmp(argv[i], "-l")) {
      list_only = 1;
    } else if (!strcmp(argv[i], "--format") && i + 1 < argc) {
      opt_format = argv[++i];
    } else if (!strcmp(argv[i], "--index") && i + 1 < argc) {
      opt_index = atoi(argv[++i]);
    } else if (!strcmp(argv[i], "--serial") && i + 1 < argc) {
      opt_serial = argv[++i];
    } else if (!strcmp(argv[i], "--v4l2") && i + 1 < argc) {
      opt_v4l2 = argv[++i];
    }
  }

  /* tail of pipeline (viewer vs loopback) */
  char pipe_proc_buf[MAX_PIPE_PROC_LEN];
  const char *pipe_proc = NULL;

  if (strcmp(cmd_name, "gst_loopback") == 0) {
    snprintf(pipe_proc_buf, sizeof(pipe_proc_buf),
             "decodebin ! autovideoconvert ! "
             "video/x-raw,format=I420 ! identity drop-allocation=true ! "
             "v4l2sink device=%s qos=false sync=false", opt_v4l2);
    pipe_proc = pipe_proc_buf;
  } else {
    /* viewer: explicit software decode for stability across envs */
    pipe_proc = "avdec_h264 ! videoconvert ! autovideosink sync=false";
  }

  if (!gst_src_init(&argc, &argv, pipe_proc))
    return -1;

  res = uvc_init(&ctx, NULL);
  if (res != UVC_SUCCESS) {
    uvc_perror(res, "uvc_init");
    return res;
  }

  if (list_only) {
    res = thetauvc_find_devices(ctx, &devlist);
    if (res != UVC_SUCCESS) {
      uvc_perror(res, "find_devices");
      uvc_exit(ctx);
      return res;
    }
    for (int i = 0; devlist && devlist[i]; i++) {
      uvc_device_descriptor_t *desc = NULL;
      if (uvc_get_device_descriptor(devlist[i], &desc) == UVC_SUCCESS) {
        printf("[%d] Vendor: %04x Product: %04x Serial: %s\n",
               i,
               desc->idVendor, desc->idProduct,
               desc->serialNumber ? desc->serialNumber : "(none)");
        uvc_free_device_descriptor(desc);
      }
    }
    uvc_free_device_list(devlist, 1);
    uvc_exit(ctx);
    return 0;
  }

  /* device selection: serial > index > default(0) */
  if (opt_serial) {
    res = find_device_by_serial(ctx, &dev, opt_serial);
  } else if (opt_index >= 0) {
    res = thetauvc_find_device(ctx, &dev, opt_index);
  } else {
    res = thetauvc_find_device(ctx, &dev, 0);
  }
  if (res != UVC_SUCCESS) {
    fprintf(stderr, "THETA not found (serial=%s index=%d)\n",
            opt_serial ? opt_serial : "n/a", opt_index);
    goto exit;
  }

  res = uvc_open(dev, &devh);
  if (res != UVC_SUCCESS) {
    fprintf(stderr, "Can't open THETA\n");
    goto exit;
  }

  /* choose stream format */
  if (!strcmp(opt_format, "4K")) {
    printf("THETA live video is 4K\n");
    res = thetauvc_get_stream_ctrl_format_size(devh,
            THETAUVC_MODE_UHD_2997, &ctrl);
  } else if (!strcmp(opt_format, "2K")) {
    printf("THETA live video is 2K\n");
    res = thetauvc_get_stream_ctrl_format_size(devh,
            THETAUVC_MODE_FHD_2997, &ctrl);
  } else {
    fprintf(stderr, "Invalid --format. Use 4K or 2K\n");
    goto exit;
  }
  if (res != UVC_SUCCESS) {
    uvc_perror(res, "get_stream_ctrl_format_size");
    goto exit;
  }

  /* keep timing info (reference) */
  src.dwFrameInterval  = ctrl.dwFrameInterval;
  src.dwClockFrequency = ctrl.dwClockFrequency;

  /* start streaming */
  gst_element_set_state(src.pipeline, GST_STATE_PLAYING);
  pthread_create(&thr, NULL, keywait, NULL);

  res = uvc_start_streaming(devh, &ctrl, cb, &src, 0);
  if (res != UVC_SUCCESS) {
    uvc_perror(res, "uvc_start_streaming");
    goto exit;
  }

  pthread_join(thr, NULL);

  uvc_stop_streaming(devh);

exit:
  if (src.pipeline) {
    gst_element_set_state(src.pipeline, GST_STATE_NULL);
    if (src.bus) gst_object_unref(src.bus);
    if (src.appsrc) gst_object_unref(src.appsrc);
    gst_object_unref(src.pipeline);
  }

  if (devh) uvc_close(devh);
  if (dev)  uvc_unref_device(dev);
  if (ctx)  uvc_exit(ctx);

  return 0;
}
