#include "lite3_sensor_gateway/protocol.hpp"
#include <algorithm>
#include <iostream>
using namespace lite3_gateway;
void check(bool x) {
  if (!x)
    throw std::runtime_error("assertion failed");
}
template <class F> void rejects(F fn) {
  bool rejected = false;
  try {
    fn();
  } catch (const std::exception &) {
    rejected = true;
  }
  check(rejected);
}
int main() {
  try {
    Envelope e;
    e.type = Type::Depth;
    e.session = 0x0102030405060708ULL;
    e.sequence = 10;
    e.source_ns = 123;
    e.raw_source_ns = 456;
    Bytes b(9000);
    for (size_t i = 0; i < b.size(); ++i)
      b[i] = i % 251;
    auto packets = fragment(e, b);
    check(packets[0].size() == 1200 && packets[0][0] == 'L' && packets[0][3] == 'W' &&
          packets[0][4] == 2 && packets[0][8] == 1 && packets[0][15] == 8);
    Reassembler a;
    Message m;
    check(!a.accept(parse_fragment(packets.back()), 1, m));
    check(!a.accept(parse_fragment(packets.back()), 1, m));
    check(a.duplicates == 1);
    bool complete = false;
    for (size_t i = 0; i + 1 < packets.size(); ++i)
      complete = a.accept(parse_fragment(packets[i]), 1.125, m);
    check(complete && m.payload == b && m.env.raw_source_ns == 456 && a.allocated() == 0 &&
          m.fragment_count == packets.size() && m.reassembly_ns == 125000000 &&
          m.first_fragment_ns == 1000000000);
    auto bad = packets;
    bad[1].back() ^= 1;
    rejects([&] {
      for (auto &p : bad)
        a.accept(parse_fragment(p), 1, m);
    });
    auto truncated = packets[0];
    truncated.pop_back();
    rejects([&] { parse_fragment(truncated); });
    auto huge = packets[0];
    huge[48] = 0xff;
    rejects([&] { parse_fragment(huge); });
    check(!a.accept(parse_fragment(packets[0]), 2, m));
    auto missing = parse_fragment(packets[1]);
    check(a.waiting_for(missing, 2.125));
    check(!a.waiting_for(parse_fragment(packets[0]), 2.125));
    check(!a.waiting_for(missing, 2.5));
    ++missing.env.session;
    check(!a.waiting_for(missing, 2.125));
    a.expire(3);
    check(!a.waiting_for(parse_fragment(packets[1]), 3));
    check(a.expired == 1 && a.allocated() == 0);
    auto incomplete = a.take_incomplete();
    check(incomplete.size() == 1 && !incomplete[0].evicted &&
          incomplete[0].fragment_count == packets.size() &&
          incomplete[0].received_count == 1 && incomplete[0].first_fragment_ns == 2000000000 &&
          incomplete[0].missing_indices.size() + 1 == packets.size() &&
          incomplete[0].missing_indices.front() == 1);
    for (int i = 0; i < 6; ++i) {
      e.sequence = 20 + i;
      auto p = fragment(e, b);
      a.accept(parse_fragment(p[0]), 4, m);
    }
    check(a.evicted == 2 && a.allocated() == 4 * b.size());
    incomplete = a.take_incomplete();
    check(incomplete.size() == 2 && incomplete[0].evicted && incomplete[1].evicted);

    // Protocol v3 image FEC: one missing data datagram in an XOR-10 block is recovered.
    Reassembler fec_assembly;
    e.type = Type::Depth;
    e.flags = 0;
    e.sequence = 40;
    auto protected_packets = fragment(e, b, true);
    check(protected_packets.size() == packets.size() + 1);
    auto parity = parse_fragment(protected_packets.back());
    check(parity.fec && parity.parity && parity.data_count == packets.size());
    complete = false;
    for (size_t i = 0; i < protected_packets.size(); ++i) {
      if (i == 2)
        continue;
      complete = fec_assembly.accept(parse_fragment(protected_packets[i]), 5.0 + i * 0.001, m);
    }
    check(complete && m.payload == b && m.fragment_count == packets.size() &&
          m.fec_packet_count == 1 && m.fec_received_count == 1 &&
          m.fec_recovered_count == 1);

    // A parity datagram is interleaved before the second data block.
    const auto multi_block = fragment(e, Bytes(kChunkSize * 11, 7), true);
    check(wire_fragment_index(multi_block[10]) == 11);
    check(wire_fragment_index(multi_block[11]) == 10);

    // Two losses in the same block exceed XOR-10 capability and remain diagnosable.
    Reassembler fec_failure;
    e.sequence = 41;
    protected_packets = fragment(e, b, true);
    for (size_t i = 0; i < protected_packets.size(); ++i)
      if (i != 2 && i != 3)
        check(!fec_failure.accept(parse_fragment(protected_packets[i]), 6.0, m));
    fec_failure.expire(7.0);
    incomplete = fec_failure.take_incomplete();
    check(incomplete.size() == 1 && incomplete[0].missing_indices.size() == 2 &&
          incomplete[0].missing_indices[0] == 2 && incomplete[0].missing_indices[1] == 3 &&
          incomplete[0].fec_packet_count == 1 && incomplete[0].fec_received_count == 1);

    e.type = Type::Heartbeat;
    e.sequence = 42;
    rejects([&] { fragment(e, Bytes{1, 2, 3}, true); });
    check(decompress_payload(compress_payload(b)) == b);
    rejects([&] { decompress_payload(Bytes{1, 2, 3}); });
    Writer w;
    w.u32(0x01020304);
    check(w.data == Bytes({1, 2, 3, 4}));
    e.type = Type::Color;
    e.flags = 2;
    auto jpeg_packets = fragment(e, Bytes{1, 2, 3});
    check(parse_fragment(jpeg_packets[0]).env.flags == 2);
    e.type = Type::Depth;
    rejects([&] { fragment(e, Bytes{1, 2, 3}); });
    e.flags = 0;
    e.type = Type::CmdVel;
    e.sequence = 27;
    e.clock = ClockDomain::System;
    e.source_ns = 1000000000ULL;
    Bytes command(48, 0);
    auto control = fragment(e, command);
    check(control.size() == 1 && parse_fragment(control[0]).env.type == Type::CmdVel);
    std::cout << "protocol tests passed\n";
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
  return 0;
}
