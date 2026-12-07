#include "lite3_sensor_gateway/protocol.hpp"
#include <algorithm>
#include <zlib.h>
/*
定义 UDP 协议：消息类型、会话号、序号、时间信息、分片、CRC 校验、压缩和有界重组。
*/
namespace lite3_gateway {
bool valid_type(Type t) {
  auto n = static_cast<uint8_t>(t);
  return (n >= 1 && n < kTypeSlots);
}
const char *type_name(Type t) {
  switch (t) {
  case Type::Heartbeat:
    return "heartbeat";
  case Type::Imu:
    return "imu";
  case Type::Odom:
    return "odom";
  case Type::Ultrasound:
    return "ultrasound";
  case Type::Handle:
    return "handle";
  case Type::Depth:
    return "depth";
  case Type::CameraInfo:
    return "camera_info";
  case Type::Color:
    return "color";
  case Type::AlignedDepth:
    return "aligned_depth";
  case Type::ColorInfo:
    return "color_info";
  case Type::AlignedInfo:
    return "aligned_info";
  case Type::TimeRequest:
    return "time_request";
  case Type::TimeResponse:
    return "time_response";
  case Type::ClockStatus:
    return "clock_status";
  case Type::CameraTf:
    return "camera_tf";
  case Type::InfraLeft:
    return "infra_left";
  case Type::InfraRight:
    return "infra_right";
  case Type::InfraLeftInfo:
    return "infra_left_info";
  case Type::InfraRightInfo:
    return "infra_right_info";
  case Type::StereoTf:
    return "stereo_tf";
  case Type::CmdVel:
    return "cmd_vel";
  default:
    return "sensor_status";
  }
}
uint32_t checksum(const Bytes &b) {
  return static_cast<uint32_t>(crc32(0, b.data(), b.size()));
}
std::vector<Bytes> fragment(const Envelope &e, const Bytes &payload, bool fec) {
  if (!valid_type(e.type) || payload.empty() || payload.size() > kMaxMessage || !e.session ||
      !e.sequence || (e.flags == 1 && !is_depth(e.type)) ||
      (e.flags == 2 && e.type != Type::Color && !is_stereo_image(e.type)) || e.flags > 2 || (fec && !is_image(e.type)))
    throw std::runtime_error("invalid message");
  const size_t data_count = (payload.size() + kChunkSize - 1) / kChunkSize;
  const size_t parity_count = fec ? (data_count + kFecGroupSize - 1) / kFecGroupSize : 0;
  const size_t count = data_count + parity_count;
  const auto crc = checksum(payload);
  std::vector<Bytes> result;
  result.reserve(count);
  const auto append = [&](uint16_t index, const uint8_t *data, size_t len) {
    Writer w;
    w.u32(0x4c334757);
    w.u8(fec ? 3 : 2);
    w.u8(static_cast<uint8_t>(e.type));
    w.u8(static_cast<uint8_t>(e.clock));
    w.u8(e.flags);
    w.u64(e.session);
    w.u64(e.sequence);
    w.u64(e.sent_ns);
    w.u64(e.source_ns);
    w.u64(e.raw_source_ns);
    w.u32(payload.size());
    w.u32(crc);
    w.u16(index);
    w.u16(count);
    w.u16(len);
    w.u16(fec ? data_count : 0);
    w.data.insert(w.data.end(), data, data + len);
    result.push_back(std::move(w.data));
  };
  for (size_t block = 0; block * kFecGroupSize < data_count; ++block) {
    const size_t begin = block * kFecGroupSize;
    const size_t end = std::min(data_count, begin + kFecGroupSize);
    Bytes parity(kChunkSize, 0);
    for (size_t i = begin; i < end; ++i) {
      const size_t offset = i * kChunkSize;
      const size_t len = std::min(kChunkSize, payload.size() - offset);
      append(static_cast<uint16_t>(i), payload.data() + offset, len);
      if (fec)
        for (size_t byte = 0; byte < len; ++byte)
          parity[byte] ^= payload[offset + byte];
    }
    if (fec)
      append(static_cast<uint16_t>(data_count + block), parity.data(), parity.size());
  }
  return result;
}
Fragment parse_fragment(const Bytes &packet) {
  if (packet.size() < kHeaderSize || packet.size() > kDatagramSize)
    throw std::runtime_error("invalid datagram size");
  Reader r(packet);
  Fragment f;
  if (r.u32() != 0x4c334757)
    throw std::runtime_error("unknown protocol");
  const auto version = r.u8();
  if (version != 2 && version != 3)
    throw std::runtime_error("unknown protocol");
  f.fec = version == 3;
  f.env.type = static_cast<Type>(r.u8());
  f.env.clock = static_cast<ClockDomain>(r.u8());
  f.env.flags = r.u8();
  f.env.session = r.u64();
  f.env.sequence = r.u64();
  f.env.sent_ns = r.u64();
  f.env.source_ns = r.u64();
  f.env.raw_source_ns = r.u64();
  f.total = r.u32();
  f.crc = r.u32();
  f.index = r.u16();
  f.count = r.u16();
  auto len = r.u16();
  auto reserved = r.u16();
  if (!valid_type(f.env.type) || static_cast<uint8_t>(f.env.clock) > 2 || f.env.flags > 2 ||
      !f.env.session || !f.env.sequence || !f.total || f.total > kMaxMessage)
    throw std::runtime_error("invalid header");
  if ((f.env.flags == 1 && !is_depth(f.env.type)) ||
      (f.env.flags == 2 && f.env.type != Type::Color && !is_stereo_image(f.env.type)))
    throw std::runtime_error("invalid compression for stream");
  const size_t expected_data_count = (f.total + kChunkSize - 1) / kChunkSize;
  f.data_count = f.fec ? reserved : f.count;
  const size_t expected_parity_count =
      f.fec ? (expected_data_count + kFecGroupSize - 1) / kFecGroupSize : 0;
  if ((!f.fec && reserved) || (f.fec && (!is_image(f.env.type) || reserved != expected_data_count)) ||
      f.data_count != expected_data_count || f.count != f.data_count + expected_parity_count ||
      f.index >= f.count)
    throw std::runtime_error("invalid fragment layout");
  f.parity = f.fec && f.index >= f.data_count;
  const size_t expected_len = f.parity
                                  ? kChunkSize
                                  : std::min(kChunkSize, size_t(f.total) -
                                                            size_t(f.index) * kChunkSize);
  if (len != expected_len || r.remaining() != len)
    throw std::runtime_error("invalid fragment layout");
  f.data.assign(packet.begin() + kHeaderSize, packet.end());
  return f;
}
Bytes compress_payload(const Bytes &b) {
  if (b.empty() || b.size() > kMaxMessage)
    throw std::runtime_error("oversized compression input");
  uLongf n = compressBound(b.size());
  Writer header;
  header.u32(b.size());
  Bytes out = header.data;
  out.resize(n + 4);
  if (compress2(out.data() + 4, &n, b.data(), b.size(), 1) != Z_OK)
    throw std::runtime_error("compression failed");
  out.resize(n + 4);
  return out;
}
Bytes decompress_payload(const Bytes &b) {
  Reader reader(b);
  const auto expected = reader.u32();
  if (!expected || expected > kMaxMessage || !reader.remaining())
    throw std::runtime_error("invalid decompressed size");
  Bytes out(expected);
  uLongf n = out.size();
  if (uncompress(out.data(), &n, b.data() + 4, b.size() - 4) != Z_OK || n != expected)
    throw std::runtime_error("invalid compressed payload");
  out.resize(n);
  return out;
}
void Reassembler::record_incomplete(const Pending &pending, double now, bool was_evicted) {
  IncompleteAssembly event;
  event.env = pending.first.env;
  event.total_bytes = pending.first.total;
  event.fragment_count = pending.first.data_count;
  event.received_count = static_cast<uint16_t>(pending.received);
  event.fec_packet_count = pending.first.count - pending.first.data_count;
  event.fec_received_count = static_cast<uint16_t>(pending.parity_received);
  event.fec_recovered_count = static_cast<uint16_t>(pending.recovered);
  event.first_fragment_ns = static_cast<uint64_t>(pending.started * 1e9);
  event.age_ns = static_cast<uint64_t>(std::max(0.0, now - pending.started) * 1e9);
  event.evicted = was_evicted;
  for (uint16_t index = 0; index < pending.first.data_count; ++index)
    if (!pending.seen[index])
      event.missing_indices.push_back(index);
  // Diagnostics must stay bounded even if the receiver is not being polled.
  if (incomplete_.size() >= 64)
    incomplete_.pop_front();
  incomplete_.push_back(std::move(event));
}
void Reassembler::recover(Pending &pending, uint16_t block) {
  if (block >= pending.parity_seen.size() || !pending.parity_seen[block])
    return;
  const size_t begin = size_t(block) * kFecGroupSize;
  const size_t end = std::min<size_t>(pending.first.data_count, begin + kFecGroupSize);
  size_t missing = end;
  size_t missing_count = 0;
  for (size_t index = begin; index < end; ++index) {
    if (!pending.seen[index]) {
      missing = index;
      ++missing_count;
    }
  }
  if (missing_count != 1)
    return;
  Bytes recovered = pending.parity_data[block];
  for (size_t index = begin; index < end; ++index) {
    if (index == missing || !pending.seen[index])
      continue;
    const size_t offset = index * kChunkSize;
    const size_t len = std::min(kChunkSize, pending.data.size() - offset);
    for (size_t byte = 0; byte < len; ++byte)
      recovered[byte] ^= pending.data[offset + byte];
  }
  const size_t offset = missing * kChunkSize;
  const size_t len = std::min(kChunkSize, pending.data.size() - offset);
  std::copy(recovered.begin(), recovered.begin() + len, pending.data.begin() + offset);
  pending.seen[missing] = true;
  ++pending.received;
  ++pending.recovered;
}
std::vector<IncompleteAssembly> Reassembler::take_incomplete() {
  std::vector<IncompleteAssembly> result;
  result.reserve(incomplete_.size());
  while (!incomplete_.empty()) {
    result.push_back(std::move(incomplete_.front()));
    incomplete_.pop_front();
  }
  return result;
}
void Reassembler::expire(double now) {
  for (auto i = pending_.begin(); i != pending_.end();) {
    if (now - i->second.started > timeout_) {
      record_incomplete(i->second, now, false);
      allocated_ -= i->second.data.size();
      i = pending_.erase(i);
      ++expired;
    } else
      ++i;
  }
}
static bool same_assembly(const Fragment &a, const Fragment &f) {
  return a.total == f.total && a.crc == f.crc && a.count == f.count &&
         a.data_count == f.data_count && a.fec == f.fec && a.env.flags == f.env.flags &&
         a.env.clock == f.env.clock && a.env.source_ns == f.env.source_ns &&
         a.env.raw_source_ns == f.env.raw_source_ns && a.env.sent_ns == f.env.sent_ns;
}
bool Reassembler::waiting_for(const Fragment &f, double now) const {
  if (session_ != f.env.session)
    return false;
  const auto it = pending_.find({static_cast<uint8_t>(f.env.type), f.env.sequence});
  if (it == pending_.end())
    return false;
  const auto &p = it->second;
  if (now - p.started > timeout_ || !same_assembly(p.first, f) || f.index >= f.count)
    return false;
  if (!f.parity)
    return f.index < p.seen.size() && !p.seen[f.index];
  if (f.index < f.data_count)
    return false;
  const auto block = size_t(f.index - f.data_count);
  if (block >= p.parity_seen.size() || p.parity_seen[block])
    return false;
  const auto first = p.seen.begin() + block * kFecGroupSize;
  const auto last = p.seen.begin() + std::min(p.seen.size(), (block + 1) * kFecGroupSize);
  return std::find(first, last, false) != last;
}
bool Reassembler::accept(const Fragment &f, double now, Message &out) {
  expire(now);
  if (session_ != f.env.session) {
    clear();
    session_ = f.env.session;
  }
  auto key = std::make_pair(static_cast<uint8_t>(f.env.type), f.env.sequence);
  auto it = pending_.find(key);
  if (it == pending_.end()) {
    while (!pending_.empty() && (pending_.size() >= 4 || allocated_ + f.total > 2 * kMaxMessage)) {
      auto oldest =
          std::min_element(pending_.begin(), pending_.end(), [](const auto &a, const auto &b) {
            return a.second.started < b.second.started;
          });
      record_incomplete(oldest->second, now, true);
      allocated_ -= oldest->second.data.size();
      pending_.erase(oldest);
      ++evicted;
    }
    Pending p;
    p.first = f;
    p.first.data.clear();
    p.data.resize(f.total);
    p.seen.resize(f.data_count);
    p.parity_data.resize(f.count - f.data_count);
    p.parity_seen.resize(f.count - f.data_count);
    p.started = now;
    allocated_ += f.total;
    it = pending_.emplace(key, std::move(p)).first;
  }
  auto &p = it->second;
  const auto &a = p.first;
  if (!same_assembly(a, f))
    throw std::runtime_error("conflicting fragment headers");
  if (f.parity) {
    const auto block = static_cast<uint16_t>(f.index - f.data_count);
    if (p.parity_seen[block]) {
      ++duplicates;
      return false;
    }
    p.parity_seen[block] = true;
    p.parity_data[block] = f.data;
    ++p.parity_received;
    recover(p, block);
  } else {
    if (p.seen[f.index]) {
      ++duplicates;
      return false;
    }
    p.seen[f.index] = true;
    ++p.received;
    std::copy(f.data.begin(), f.data.end(), p.data.begin() + size_t(f.index) * kChunkSize);
    if (f.fec)
      recover(p, static_cast<uint16_t>(f.index / kFecGroupSize));
  }
  if (p.received != p.seen.size())
    return false;
  out.env = f.env;
  out.payload = std::move(p.data);
  out.fragment_count = f.data_count;
  out.fec_packet_count = f.count - f.data_count;
  out.fec_received_count = static_cast<uint16_t>(p.parity_received);
  out.fec_recovered_count = static_cast<uint16_t>(p.recovered);
  out.first_fragment_ns = static_cast<uint64_t>(p.started * 1e9);
  out.reassembly_ns = static_cast<uint64_t>(std::max(0.0, now - p.started) * 1e9);
  allocated_ -= f.total;
  pending_.erase(it);
  if (checksum(out.payload) != f.crc)
    throw std::runtime_error("CRC mismatch");
  return true;
}
} // namespace lite3_gateway
