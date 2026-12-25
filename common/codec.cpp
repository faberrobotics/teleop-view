#include "codec.h"
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/opt.h>
}
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>

static void die(const char* s) { std::fprintf(stderr, "codec: %s\n", s); std::exit(2); }
static void copyOut(const AVFrame* a, RawFrame& f) {
  int w = f.w = a->width, h = f.h = a->height;
  f.yuv.resize(size_t(w) * h * 3 / 2);
  uint8_t* o = f.yuv.data();
  for (int k = 0; k < 3; k++)
    for (int y = 0, W = k ? w / 2 : w, H = k ? h / 2 : h; y < H; y++, o += W) std::memcpy(o, a->data[k] + y * a->linesize[k], W);
}

struct Encoder::Impl { AVCodecContext* c = nullptr; AVFrame* f = nullptr; AVPacket* k = nullptr; EncoderOptions o; int64_t n = 0; };
Encoder::Encoder(const EncoderOptions& o, int64_t bps) : p(new Impl) {
  av_log_set_level(AV_LOG_ERROR);
  p->o = o;
  const AVCodec* codec = avcodec_find_encoder_by_name("libx264");
  if (!codec) die("FFmpeg was built without libx264");
  AVCodecContext* c = p->c = avcodec_alloc_context3(codec);
  c->width = o.width, c->height = o.height, c->pix_fmt = AV_PIX_FMT_YUV420P;
  c->time_base = {1, o.fps}, c->framerate = {o.fps, 1};
  c->gop_size = o.gop > 0 ? o.gop : 100000, c->max_b_frames = 0;
  c->thread_type = FF_THREAD_SLICE, c->thread_count = 4;
  c->bit_rate = c->rc_max_rate = bps, c->rc_buffer_size = int(bps * o.vbvFrames / o.fps);
  const int slices = std::max(4, o.slices);  // the encoder chip works on four slices at once
  c->slices = slices;
  std::string x = "force-cfr=1:scenecut=0:threads=4:sliced-threads=1:slices=" + std::to_string(slices);
  if (o.intraRefresh) x += ":intra-refresh=1";
  if (!o.x264.empty()) x += ":" + o.x264;
  av_opt_set(c->priv_data, "preset", "superfast", 0);
  av_opt_set(c->priv_data, "tune", "zerolatency", 0);
  av_opt_set(c->priv_data, "forced-idr", "1", 0);
  av_opt_set(c->priv_data, "x264-params", x.c_str(), 0);
  if (avcodec_open2(c, codec, nullptr) < 0) die("cannot open the encoder");
  p->f = av_frame_alloc(), p->k = av_packet_alloc();
  p->f->format = c->pix_fmt, p->f->width = o.width, p->f->height = o.height;
  av_frame_get_buffer(p->f, 0);
}
Encoder::~Encoder() { av_packet_free(&p->k); av_frame_free(&p->f); avcodec_free_context(&p->c); delete p; }
void Encoder::setBitrate(int64_t b) { p->c->bit_rate = p->c->rc_max_rate = b; p->c->rc_buffer_size = int(b * p->o.vbvFrames / p->o.fps); }
EncodedFrame Encoder::encode(const RawFrame& r, int64_t now, bool key, const std::vector<Roi>& roi) {
  AVFrame* f = p->f;
  av_frame_make_writable(f);
  const uint8_t* s = r.yuv.data();
  for (int k = 0; k < 3; k++)
    for (int y = 0, W = k ? r.w / 2 : r.w, H = k ? r.h / 2 : r.h; y < H; y++, s += W) std::memcpy(f->data[k] + y * f->linesize[k], s, W);
  f->pts = p->n++, f->pict_type = key ? AV_PICTURE_TYPE_I : AV_PICTURE_TYPE_NONE;
  av_frame_remove_side_data(f, AV_FRAME_DATA_REGIONS_OF_INTEREST);
  if (!roi.empty()) {
    AVFrameSideData* d = av_frame_new_side_data(f, AV_FRAME_DATA_REGIONS_OF_INTEREST, roi.size() * sizeof(AVRegionOfInterest));
    auto* a = reinterpret_cast<AVRegionOfInterest*>(d->data);
    for (size_t i = 0; i < roi.size(); i++) {
      a[i] = {};
      a[i].self_size = sizeof(AVRegionOfInterest);
      a[i].top = std::max(0, roi[i].y), a[i].bottom = std::min(r.h, roi[i].y + roi[i].h);
      a[i].left = std::max(0, roi[i].x), a[i].right = std::min(r.w, roi[i].x + roi[i].w);
      a[i].qoffset = {int(roi[i].qoffset * 1000), 1000};
    }
  }
  if (avcodec_send_frame(p->c, f) < 0) die("encode");
  EncodedFrame e;
  e.seq = r.seq, e.readyUs = now + kEncodeUs;
  while (avcodec_receive_packet(p->c, p->k) == 0) {
    e.data.insert(e.data.end(), p->k->data, p->k->data + p->k->size), e.key |= (p->k->flags & AV_PKT_FLAG_KEY) != 0;
    av_packet_unref(p->k);
  }
  return e;
}

struct Decoder::Impl { AVCodecContext* c = nullptr; AVFrame* f = nullptr; AVPacket* k = nullptr; std::deque<std::pair<int64_t, FramePtr>> q; int64_t busy = 0; };
static AVCodecContext* openDec(AVCodecID id, const AVCodecParameters* par) {
  const AVCodec* d = avcodec_find_decoder(id);
  AVCodecContext* c = avcodec_alloc_context3(d);
  if (par) avcodec_parameters_to_context(c, par);
  c->thread_type = FF_THREAD_SLICE, c->thread_count = 8;
  if (!par) c->flags |= AV_CODEC_FLAG_LOW_DELAY, c->flags |= AV_CODEC_FLAG_OUTPUT_CORRUPT, c->flags2 |= AV_CODEC_FLAG2_SHOW_ALL;
  if (avcodec_open2(c, d, nullptr) < 0) die("cannot open the decoder");
  return c;
}
Decoder::Decoder() : p(new Impl) { av_log_set_level(AV_LOG_FATAL); p->c = openDec(AV_CODEC_ID_H264, nullptr); p->f = av_frame_alloc(), p->k = av_packet_alloc(); }
Decoder::~Decoder() { av_packet_free(&p->k); av_frame_free(&p->f); avcodec_free_context(&p->c); delete p; }
void Decoder::reset() { avcodec_flush_buffers(p->c); p->q.clear(); }
void Decoder::submit(uint32_t seq, int64_t trig, const Bytes& b, int64_t now) {
  if (b.empty() || av_new_packet(p->k, int(b.size())) < 0) return;
  std::memcpy(p->k->data, b.data(), b.size());
  p->busy = std::max(p->busy, now) + kDecodeUs;
  avcodec_send_packet(p->c, p->k);
  av_packet_unref(p->k);
  while (avcodec_receive_frame(p->c, p->f) == 0) {
    auto r = std::make_shared<RawFrame>();
    r->seq = seq, r->triggerUs = trig;
    copyOut(p->f, *r);
    p->q.push_back({p->busy, r});
  }
}
FramePtr Decoder::poll(int64_t now) {
  if (p->q.empty() || p->q.front().first > now) return nullptr;
  FramePtr f = p->q.front().second;
  p->q.pop_front();
  return f;
}

struct VideoReader::Impl { AVFormatContext* i = nullptr; AVCodecContext* c = nullptr; AVFrame* f = nullptr; AVPacket* k = nullptr; int s = 0; uint32_t n = 0; bool end = false; };
VideoReader::VideoReader(const std::string& path) : p(new Impl) {
  if (avformat_open_input(&p->i, path.c_str(), nullptr, nullptr) < 0 || avformat_find_stream_info(p->i, nullptr) < 0) die(("cannot open " + path).c_str());
  p->s = av_find_best_stream(p->i, AVMEDIA_TYPE_VIDEO, -1, -1, nullptr, 0);
  p->c = openDec(p->i->streams[p->s]->codecpar->codec_id, p->i->streams[p->s]->codecpar);
  p->f = av_frame_alloc(), p->k = av_packet_alloc();
}
VideoReader::~VideoReader() { av_packet_free(&p->k); av_frame_free(&p->f); avcodec_free_context(&p->c); avformat_close_input(&p->i); delete p; }
bool VideoReader::next(RawFrame& f) {
  for (;;) {
    if (avcodec_receive_frame(p->c, p->f) == 0) { copyOut(p->f, f); f.seq = p->n++; return true; }
    if (p->end) return false;
    if (av_read_frame(p->i, p->k) < 0) { p->end = true; avcodec_send_packet(p->c, nullptr); continue; }
    if (p->k->stream_index == p->s) avcodec_send_packet(p->c, p->k);
    av_packet_unref(p->k);
  }
}

bool Calib::load(const std::string& path) {
  std::ifstream in(path);
  std::string line, k;
  while (std::getline(in, line)) {
    std::istringstream s(line);
    if (!(s >> k) || k[0] == '#') continue;
    if (k == "eye_px") s >> eyePx;
    else if (k == "f_px") s >> f;
    else if (k == "centre") s >> cx >> cy;
    else if (k == "theta_max_deg") { s >> thetaMax; thetaMax *= M_PI / 180; }
    else if (k == "exposure_us") s >> exposureUs;
    else for (int e = 0; e < 2; e++) {
      const std::string n = e ? "right." : "left.";
      if (k == n + "lens") s >> lens[e].x >> lens[e].y >> lens[e].z;
      if (k == n + "R") for (double& v : R[e].m) s >> v;
    }
  }
  return f > 0;
}
