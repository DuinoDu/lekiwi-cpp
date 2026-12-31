#include <cassert>
#include <iostream>
#include <vector>

#include "lekiwi/feetech_bus.hpp"

using namespace lekiwi;

int main() {
  // 1. PING packet: FF FF 01 02 01 FB
  auto ping = buildInstructionPacket(1, 0x01, {});
  std::vector<uint8_t> exp_ping = {0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB};
  assert(ping == exp_ping);

  // 2. READ present_position (addr 56, size 2)
  auto rd = buildInstructionPacket(2, 0x02, {56, 2});
  assert(rd.size() == 8);
  assert(rd[2] == 2 && rd[3] == 4 && rd[4] == 0x02 && rd[5] == 56 && rd[6] == 2);
  assert(rd[7] == static_cast<uint8_t>((~(2 + 4 + 2 + 56 + 2)) & 0xFF));

  // 3. SYNC_READ header (broadcast ID 0xFE, instr 0x82)
  auto srd = buildInstructionPacket(0xFE, 0x82, {56, 2, 1, 2, 3});
  assert(srd[2] == 0xFE && srd[4] == 0x82 && srd[3] == 7);
  assert(srd.size() == 11);

  // 4. Sign-magnitude encode/decode (goal_velocity bit15, homing_offset bit11)
  const RegSpec* gv = findReg("Goal_Velocity");
  assert(gv && gv->addr == 46 && gv->size == 2 && gv->sign_mag && gv->sign_bit == 15);
  assert(encodeRegValue(-900, *gv) == (0x8000 | 900));
  assert(encodeRegValue(900, *gv) == 900);
  assert(decodeRegValue(0x8000 | 900, *gv) == -900);
  assert(decodeRegValue(900, *gv) == 900);
  assert(decodeRegValue(0, *gv) == 0);

  const RegSpec* ho = findReg("homing_offset");
  assert(ho && ho->addr == 31 && ho->sign_bit == 11);
  assert(encodeRegValue(-100, *ho) == (0x800 | 100));
  assert(decodeRegValue(0x800 | 100, *ho) == -100);

  const RegSpec* gp = findReg("goal_position");
  assert(gp && gp->addr == 42 && gp->size == 2);
  const RegSpec* p = findReg("Present_Position");
  assert(p && p->addr == 56 && p->size == 2);
  const RegSpec* pv = findReg("present_voltage");
  assert(pv && pv->addr == 62 && pv->size == 1 && !pv->sign_mag);
  const RegSpec* op = findReg("operating_mode");
  assert(op && op->addr == 33);
  const RegSpec* te = findReg("torque_enable");
  assert(te && te->addr == 40);
  const RegSpec* dcoef = findReg("d_coefficient");
  assert(dcoef && dcoef->addr == 22);
  const RegSpec* icoef = findReg("i_coefficient");
  assert(icoef && icoef->addr == 23);

  assert(findReg("nonexistent_reg") == nullptr);

  // 5. Unsigned 2-byte mask does not corrupt values above 32767
  const RegSpec* mm = findReg("max_position_limit");
  assert(mm && decodeRegValue(4095, *mm) == 4095);

  std::cout << "[PASS] test_feetech_frames" << std::endl;
  return 0;
}
