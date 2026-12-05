// SPDX-License-Identifier: BSD-2-Clause-Patent
// Qualcomm SDM660 (lavender) eMMC controller driver (qcom,sdhci-msm-v5 @ 0x0c0c4000).
// Operates on the already UEFI-initialized (SdccDxe) eMMC controller & card without
// resetting clocks, regulators, DLL tuning, or card bus mode.
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/storage/IOBlockStorageDevice.h>
#include <IOKit/storage/IOStorageDeviceCharacteristics.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSString.h>
#include <kern/clock.h>
#include <kern/task.h>
#include <pexpert/pexpert.h>

extern "C" {
volatile uint32_t native_emmc_ready = 0;
volatile uint64_t native_emmc_sectors = 0;
volatile uint64_t native_emmc_reads = 0;
volatile uint64_t native_emmc_writes = 0;
volatile uint64_t native_emmc_errors = 0;
volatile uint32_t native_emmc_dma_mode = 0; // 0 = PIO, 1 = ADMA2-64
}

namespace {
constexpr uint64_t kSdhciBasePhys   = 0x0c0c4000ULL;
constexpr uint64_t kSdhciSize       = 0x1000ULL;
constexpr uint64_t kCmdqBasePhys    = 0x0c0c5000ULL;
constexpr uint64_t kCmdqSize        = 0x1000ULL;
constexpr uint32_t kSectorSize      = 512U;
constexpr uint32_t kMaxBlocksPerXfer = 128U; // 64 KiB
constexpr uint32_t kBounceBytes     = kMaxBlocksPerXfer * kSectorSize;

// Hard write-safety fence: writes (when emmc-rw=1 is explicitly passed) are
// strictly confined to the lavender userdata partition (mmcblk0p66).
constexpr uint64_t kUserdataFirstLba = 15466496ULL;
constexpr uint64_t kUserdataCount    = 45604831ULL;

// Standard SDHCI 3.0/4.0 register offsets
constexpr unsigned kRegBlockSize     = 0x04;
constexpr unsigned kRegBlockCount    = 0x06;
constexpr unsigned kRegArgument      = 0x08;
constexpr unsigned kRegTransferMode  = 0x0C;
constexpr unsigned kRegCommand       = 0x0E;
constexpr unsigned kRegBufferData    = 0x20;
constexpr unsigned kRegPresentState  = 0x24;
constexpr unsigned kRegHostControl1  = 0x28;
constexpr unsigned kRegPowerControl  = 0x29;
constexpr unsigned kRegClockControl  = 0x2C;
constexpr unsigned kRegTimeoutCtrl   = 0x2E;
constexpr unsigned kRegSwReset       = 0x2F;
constexpr unsigned kRegNormalIntSt   = 0x30;
constexpr unsigned kRegErrorIntSt    = 0x32;
constexpr unsigned kRegNormalIntEn   = 0x34;
constexpr unsigned kRegErrorIntEn    = 0x36;
constexpr unsigned kRegNormalSigEn   = 0x38;
constexpr unsigned kRegErrorSigEn    = 0x3A;
constexpr unsigned kRegAutoCmdErr    = 0x3C;
constexpr unsigned kRegHostControl2  = 0x3E;
constexpr unsigned kRegCaps0         = 0x40;
constexpr unsigned kRegCaps1         = 0x44;
constexpr unsigned kRegAdmaErr       = 0x54;
constexpr unsigned kRegAdmaAddrLo    = 0x58;
constexpr unsigned kRegAdmaAddrHi    = 0x5C;

// CQE (Command Queue Engine) register offsets at kCmdqBasePhys
constexpr unsigned kCqCfg            = 0x08;
constexpr unsigned kCqTcn            = 0x14;
constexpr unsigned kCqDpt            = 0x2C;

// Present State bits
constexpr uint32_t kStateCmdInhibit  = 1U << 0;
constexpr uint32_t kStateDatInhibit  = 1U << 1;

// Normal Interrupt Status bits
constexpr uint16_t kIntCmdComplete   = 1U << 0;
constexpr uint16_t kIntXferComplete  = 1U << 1;
constexpr uint16_t kIntBufWriteReady = 1U << 4;
constexpr uint16_t kIntBufReadReady  = 1U << 5;
constexpr uint16_t kIntError         = 1U << 15;

// Transfer Mode bits
constexpr uint16_t kTmDmaEn          = 1U << 0;
constexpr uint16_t kTmBlkCntEn       = 1U << 1;
constexpr uint16_t kTmAutoCmd12      = 1U << 2;
constexpr uint16_t kTmDataRead       = 1U << 4;
constexpr uint16_t kTmMultiBlk       = 1U << 5;

// Command flags: Data Present (bit 5) | Index Check (bit 4) | CRC Check (bit 3) | Resp 48 (bit 1)
constexpr uint16_t kCmdDataFlags     = 0x003A;

// 64-bit ADMA2 descriptor (16 bytes per SDHCI 4.0 / 64-bit addressing)
struct Adma2Desc64 {
  uint16_t attr;
  uint16_t len;
  uint32_t addrLo;
  uint32_t addrHi;
  uint32_t reserved;
};
static_assert(sizeof(Adma2Desc64) == 16, "ADMA2 64-bit descriptor size");

inline void ioBarrier() { __asm__ volatile("dsb sy" ::: "memory"); }

inline void cleanInvalidateRange(const void *ptr, size_t bytes) {
  uint64_t ctr = 0;
  __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
  size_t line = 4U << ((ctr >> 16) & 0xFU);
  uintptr_t cur = reinterpret_cast<uintptr_t>(ptr) & ~(line - 1U);
  uintptr_t end = reinterpret_cast<uintptr_t>(ptr) + bytes;
  __asm__ volatile("dsb sy" ::: "memory");
  while (cur < end) {
    __asm__ volatile("dc civac, %0" :: "r"(cur) : "memory");
    cur += line;
  }
  __asm__ volatile("dsb sy" ::: "memory");
}
} // namespace

class NativeEmmc : public IOBlockStorageDevice {
  OSDeclareDefaultStructors(NativeEmmc)

  IODeviceMemory *hcMem = nullptr;
  IOMemoryMap *hcMap = nullptr;
  IODeviceMemory *cqMem = nullptr;
  IOMemoryMap *cqMap = nullptr;
  IOBufferMemoryDescriptor *bounceMem = nullptr;
  IOBufferMemoryDescriptor *admaMem = nullptr;
  IOLock *gate = nullptr;

  uintptr_t hcBase = 0;
  uintptr_t cqBase = 0;
  uint64_t bouncePhys = 0;
  uint64_t admaPhys = 0;
  uint64_t capacity = 0;
  bool online = false;
  bool writable = false;
  bool useAdma = false;

  uint8_t  read8(unsigned off)  const { return *reinterpret_cast<volatile uint8_t  *>(hcBase + off); }
  uint16_t read16(unsigned off) const { return *reinterpret_cast<volatile uint16_t *>(hcBase + off); }
  uint32_t read32(unsigned off) const { return *reinterpret_cast<volatile uint32_t *>(hcBase + off); }
  void write8(unsigned off, uint8_t v)   { *reinterpret_cast<volatile uint8_t  *>(hcBase + off) = v; ioBarrier(); }
  void write16(unsigned off, uint16_t v) { *reinterpret_cast<volatile uint16_t *>(hcBase + off) = v; ioBarrier(); }
  void write32(unsigned off, uint32_t v) { *reinterpret_cast<volatile uint32_t *>(hcBase + off) = v; ioBarrier(); }

  uint32_t cqRead32(unsigned off) const { return *reinterpret_cast<volatile uint32_t *>(cqBase + off); }
  void cqWrite32(unsigned off, uint32_t v) { *reinterpret_cast<volatile uint32_t *>(cqBase + off) = v; ioBarrier(); }

  void resetCmdDat();
  bool waitInhibitClear(uint32_t mask, uint32_t timeoutMs);
  bool waitIntStatus(uint16_t mask, uint32_t timeoutMs, uint16_t *outNorm, uint16_t *outErr);
  IOReturn xferPio(uint8_t cmdIdx, uint32_t arg, uint32_t nblocks, bool isRead, uint8_t *buf);
  IOReturn xferAdma(uint8_t cmdIdx, uint32_t arg, uint32_t nblocks, bool isRead, uint8_t *buf);
  IOReturn doXfer(uint8_t cmdIdx, uint32_t arg, uint32_t nblocks, bool isRead, uint8_t *buf);

public:
  IOService *probe(IOService *provider, SInt32 *score) override;
  bool start(IOService *provider) override;
  void stop(IOService *provider) override;
  void free() override;

  IOReturn doEjectMedia() override { return kIOReturnUnsupported; }
  IOReturn doFormatMedia(UInt64) override { return kIOReturnUnsupported; }
  UInt32 doGetFormatCapacities(UInt64 *, UInt32) const override { return 0; }
  char *getVendorString() override { return const_cast<char *>("Qualcomm"); }
  char *getProductString() override { return const_cast<char *>("SDM660 eMMC SDHCI-v5"); }
  char *getRevisionString() override { return const_cast<char *>("1.0"); }
  char *getAdditionalDeviceInfoString() override { return const_cast<char *>("qcom,sdhci-msm-v5"); }
  IOReturn reportBlockSize(UInt64 *value) override { *value = kSectorSize; return kIOReturnSuccess; }
  IOReturn reportEjectability(bool *value) override { *value = false; return kIOReturnSuccess; }
  IOReturn reportMaxValidBlock(UInt64 *value) override { *value = capacity ? capacity - 1 : 0; return kIOReturnSuccess; }
  IOReturn reportMediaState(bool *present, bool *changed) override {
    *present = online;
    if (changed) *changed = false;
    return kIOReturnSuccess;
  }
  IOReturn reportRemovability(bool *value) override { *value = false; return kIOReturnSuccess; }
  IOReturn reportWriteProtection(bool *value) override { *value = !writable; return kIOReturnSuccess; }
  IOReturn doSynchronizeCache() override { return online ? kIOReturnSuccess : kIOReturnNotReady; }
  IOReturn doSynchronize(UInt64, UInt64, IOOptionBits) override { return doSynchronizeCache(); }
  IOReturn getWriteCacheState(bool *value) override { *value = false; return kIOReturnSuccess; }
  IOReturn setWriteCacheState(bool) override { return kIOReturnUnsupported; }
  IOReturn doAsyncReadWrite(IOMemoryDescriptor *buffer, UInt64 block, UInt64 count,
                            IOStorageAttributes *attributes, IOStorageCompletion *completion) override;
};

OSDefineMetaClassAndStructors(NativeEmmc, IOBlockStorageDevice)

IOService *NativeEmmc::probe(IOService *provider, SInt32 *score)
{
  OSData *compat = OSDynamicCast(OSData, provider->getProperty("compatible"));
  if (!compat) return nullptr;
  const char *bytes = static_cast<const char *>(compat->getBytesNoCopy());
  unsigned len = compat->getLength();
  constexpr const char kMatch[] = "qcom,sdhci-msm-v5";
  if (len < sizeof(kMatch) || memcmp(bytes, kMatch, sizeof(kMatch)) != 0) return nullptr;
  IOLog("NativeEmmc: probe matched %s\n", provider->getName());
  return IOBlockStorageDevice::probe(provider, score);
}

void NativeEmmc::resetCmdDat()
{
  // Reset ONLY CMD (bit 1) and DAT (bit 2) lines — NEVER SW_RESET_ALL (bit 0)!
  write8(kRegSwReset, 0x06);
  uint64_t deadline = 0;
  clock_interval_to_deadline(100, kMillisecondScale, &deadline);
  while ((read8(kRegSwReset) & 0x06) != 0) {
    if (mach_absolute_time() >= deadline) break;
    IODelay(10);
  }
  write16(kRegNormalIntSt, 0xFFFF);
  write16(kRegErrorIntSt, 0xFFFF);
}

bool NativeEmmc::waitInhibitClear(uint32_t mask, uint32_t timeoutMs)
{
  uint64_t deadline = 0;
  clock_interval_to_deadline(timeoutMs, kMillisecondScale, &deadline);
  while ((read32(kRegPresentState) & mask) != 0) {
    if (mach_absolute_time() >= deadline) return false;
    IODelay(1);
  }
  return true;
}

bool NativeEmmc::waitIntStatus(uint16_t mask, uint32_t timeoutMs, uint16_t *outNorm, uint16_t *outErr)
{
  uint64_t deadline = 0;
  clock_interval_to_deadline(timeoutMs, kMillisecondScale, &deadline);
  for (;;) {
    uint16_t norm = read16(kRegNormalIntSt);
    uint16_t err  = read16(kRegErrorIntSt);
    if ((norm & kIntError) != 0 || err != 0) {
      if (outNorm) *outNorm = norm;
      if (outErr)  *outErr  = err;
      return false;
    }
    if ((norm & mask) != 0) {
      if (outNorm) *outNorm = norm;
      if (outErr)  *outErr  = 0;
      return true;
    }
    if (mach_absolute_time() >= deadline) {
      if (outNorm) *outNorm = norm;
      if (outErr)  *outErr  = err;
      return false;
    }
    IODelay(1);
  }
}

IOReturn NativeEmmc::xferPio(uint8_t cmdIdx, uint32_t arg, uint32_t nblocks, bool isRead, uint8_t *buf)
{
  if (!waitInhibitClear(kStateCmdInhibit | kStateDatInhibit, 500)) {
    resetCmdDat();
    if (!waitInhibitClear(kStateCmdInhibit | kStateDatInhibit, 500)) return kIOReturnTimeout;
  }

  write16(kRegNormalIntSt, 0xFFFF);
  write16(kRegErrorIntSt, 0xFFFF);
  write8(kRegTimeoutCtrl, 0x0E);
  write16(kRegBlockSize, static_cast<uint16_t>(0x7000U | kSectorSize));
  write16(kRegBlockCount, static_cast<uint16_t>(nblocks));
  write32(kRegArgument, arg);

  uint16_t tm = 0;
  if (isRead) tm |= kTmDataRead;
  if (nblocks > 1) tm |= static_cast<uint16_t>(kTmMultiBlk | kTmBlkCntEn | kTmAutoCmd12);
  write16(kRegTransferMode, tm);
  write16(kRegCommand, static_cast<uint16_t>((static_cast<uint16_t>(cmdIdx) << 8) | kCmdDataFlags));

  uint16_t norm = 0, err = 0;
  if (!waitIntStatus(kIntCmdComplete, 1000, &norm, &err)) {
    IOLog("NativeEmmc: PIO cmd%u err norm=0x%x err=0x%x st=0x%x\n", cmdIdx, norm, err, read32(kRegPresentState));
    resetCmdDat();
    return kIOReturnIOError;
  }
  write16(kRegNormalIntSt, kIntCmdComplete);

  uint16_t readyBit = isRead ? kIntBufReadReady : kIntBufWriteReady;
  for (uint32_t b = 0; b < nblocks; ++b) {
    if (!waitIntStatus(readyBit, 2000, &norm, &err)) {
      IOLog("NativeEmmc: PIO cmd%u blk %u/%u err norm=0x%x err=0x%x st=0x%x\n",
            cmdIdx, b, nblocks, norm, err, read32(kRegPresentState));
      resetCmdDat();
      return kIOReturnIOError;
    }
    write16(kRegNormalIntSt, readyBit);
    uint8_t *dst = buf + static_cast<size_t>(b) * kSectorSize;
    if (isRead) {
      for (uint32_t w = 0; w < kSectorSize / 4; ++w) {
        uint32_t val = *reinterpret_cast<volatile uint32_t *>(hcBase + kRegBufferData);
        memcpy(dst + w * 4, &val, 4);
      }
    } else {
      for (uint32_t w = 0; w < kSectorSize / 4; ++w) {
        uint32_t val = 0;
        memcpy(&val, dst + w * 4, 4);
        *reinterpret_cast<volatile uint32_t *>(hcBase + kRegBufferData) = val;
      }
      ioBarrier();
    }
  }

  if (!waitIntStatus(kIntXferComplete, 2000, &norm, &err)) {
    IOLog("NativeEmmc: PIO cmd%u xfer-end err norm=0x%x err=0x%x acmd=0x%x\n",
          cmdIdx, norm, err, read16(kRegAutoCmdErr));
    resetCmdDat();
    return kIOReturnIOError;
  }
  write16(kRegNormalIntSt, kIntXferComplete);
  return kIOReturnSuccess;
}

IOReturn NativeEmmc::xferAdma(uint8_t cmdIdx, uint32_t arg, uint32_t nblocks, bool isRead, uint8_t *buf)
{
  if (!bounceMem || !admaMem || nblocks > kMaxBlocksPerXfer) return kIOReturnBadArgument;
  if (!waitInhibitClear(kStateCmdInhibit | kStateDatInhibit, 500)) {
    resetCmdDat();
    if (!waitInhibitClear(kStateCmdInhibit | kStateDatInhibit, 500)) return kIOReturnTimeout;
  }

  uint32_t bytes = nblocks * kSectorSize;
  uint8_t *bounce = static_cast<uint8_t *>(bounceMem->getBytesNoCopy());
  if (!isRead && buf != bounce) memcpy(bounce, buf, bytes);
  cleanInvalidateRange(bounce, bytes);

  // Build single 64-bit ADMA2 descriptor (length=0 means 65536 bytes in SDHCI ADMA2)
  Adma2Desc64 *desc = static_cast<Adma2Desc64 *>(admaMem->getBytesNoCopy());
  desc->attr     = 0x0023; // VALID (1) | END (2) | TRAN (0x20)
  desc->len      = static_cast<uint16_t>(bytes & 0xFFFFU);
  desc->addrLo   = static_cast<uint32_t>(bouncePhys & 0xFFFFFFFFULL);
  desc->addrHi   = static_cast<uint32_t>(bouncePhys >> 32);
  desc->reserved = 0;
  cleanInvalidateRange(desc, sizeof(Adma2Desc64));

  // Select 64-bit ADMA2 in HOST_CONTROL1[4:3] = 11 (0x18) without disturbing bus-width bits
  uint8_t hc1 = static_cast<uint8_t>((read8(kRegHostControl1) & ~0x18U) | 0x18U);
  write8(kRegHostControl1, hc1);
  // Enable 64-bit addressing (bit 13) + Host Version 4 Enable (bit 12) if supported in CAPS0
  uint16_t hc2 = read16(kRegHostControl2);
  if ((hc2 & 0x3000U) != 0x3000U) {
    write16(kRegHostControl2, static_cast<uint16_t>(hc2 | 0x3000U));
  }

  write16(kRegNormalIntSt, 0xFFFF);
  write16(kRegErrorIntSt, 0xFFFF);
  write8(kRegTimeoutCtrl, 0x0E);
  write32(kRegAdmaAddrLo, static_cast<uint32_t>(admaPhys & 0xFFFFFFFFULL));
  write32(kRegAdmaAddrHi, static_cast<uint32_t>(admaPhys >> 32));
  write16(kRegBlockSize, static_cast<uint16_t>(0x7000U | kSectorSize));
  write16(kRegBlockCount, static_cast<uint16_t>(nblocks));
  write32(kRegArgument, arg);

  uint16_t tm = kTmDmaEn;
  if (isRead) tm |= kTmDataRead;
  if (nblocks > 1) tm |= static_cast<uint16_t>(kTmMultiBlk | kTmBlkCntEn | kTmAutoCmd12);
  write16(kRegTransferMode, tm);
  write16(kRegCommand, static_cast<uint16_t>((static_cast<uint16_t>(cmdIdx) << 8) | kCmdDataFlags));

  uint16_t norm = 0, err = 0;
  if (!waitIntStatus(kIntXferComplete, 2000, &norm, &err)) {
    IOLog("NativeEmmc: ADMA cmd%u err norm=0x%x err=0x%x adma=0x%x st=0x%x\n",
          cmdIdx, norm, err, read8(kRegAdmaErr), read32(kRegPresentState));
    resetCmdDat();
    return kIOReturnIOError;
  }
  write16(kRegNormalIntSt, 0xFFFF);
  if (isRead) {
    cleanInvalidateRange(bounce, bytes);
    if (buf != bounce) memcpy(buf, bounce, bytes);
  }
  return kIOReturnSuccess;
}

IOReturn NativeEmmc::doXfer(uint8_t cmdIdx, uint32_t arg, uint32_t nblocks, bool isRead, uint8_t *buf)
{
  return useAdma ? xferAdma(cmdIdx, arg, nblocks, isRead, buf)
                 : xferPio(cmdIdx, arg, nblocks, isRead, buf);
}

bool NativeEmmc::start(IOService *provider)
{
  if (!IOBlockStorageDevice::start(provider)) return false;

  hcMem = IODeviceMemory::withRange(kSdhciBasePhys, kSdhciSize);
  cqMem = IODeviceMemory::withRange(kCmdqBasePhys, kCmdqSize);
  if (!hcMem || !cqMem) {
    IOLog("NativeEmmc: failed to create IODeviceMemory\n");
    return false;
  }
  hcMap = hcMem->map(kIOMapInhibitCache);
  cqMap = cqMem->map(kIOMapInhibitCache);
  if (!hcMap || !cqMap) {
    IOLog("NativeEmmc: failed to map MMIO\n");
    return false;
  }
  hcBase = static_cast<uintptr_t>(hcMap->getVirtualAddress());
  cqBase = static_cast<uintptr_t>(cqMap->getVirtualAddress());

  uint32_t pstate = read32(kRegPresentState);
  uint8_t  hc1    = read8(kRegHostControl1);
  uint8_t  pwr    = read8(kRegPowerControl);
  uint16_t clk    = read16(kRegClockControl);
  uint16_t hc2    = read16(kRegHostControl2);
  uint32_t caps0  = read32(kRegCaps0);
  uint32_t caps1  = read32(kRegCaps1);
  uint32_t cqcfg  = cqRead32(kCqCfg);

  IOLog("NativeEmmc: hc=0x%llx pst=0x%x hc1=0x%x pwr=0x%x clk=0x%x hc2=0x%x caps=0x%x/%x cq=0x%x\n",
        static_cast<unsigned long long>(kSdhciBasePhys), pstate, hc1, pwr, clk, hc2, caps0, caps1, cqcfg);

  // If UEFI left CQE enabled, disable it cleanly so legacy SDHCI registers own the bus.
  if ((cqcfg & 1U) != 0) {
    uint64_t deadline = 0;
    clock_interval_to_deadline(200, kMillisecondScale, &deadline);
    while ((cqRead32(kCqDpt) != 0 || cqRead32(kCqTcn) != 0) && mach_absolute_time() < deadline) {
      IODelay(10);
    }
    cqWrite32(kCqCfg, cqcfg & ~1U);
    IOLog("NativeEmmc: disabled CQE (cqcfg=0x%x)\n", cqRead32(kCqCfg));
  }

  // Pure polling mode: enable status bits, disable IRQ signals.
  write16(kRegNormalSigEn, 0x0000);
  write16(kRegErrorSigEn, 0x0000);
  write16(kRegNormalIntEn, 0x00FF);
  write16(kRegErrorIntEn, 0xFFFF);
  write16(kRegNormalIntSt, 0xFFFF);
  write16(kRegErrorIntSt, 0xFFFF);

  gate = IOLockAlloc();
  bounceMem = IOBufferMemoryDescriptor::inTaskWithOptions(
      kernel_task, static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
      kBounceBytes, 4096);
  admaMem = IOBufferMemoryDescriptor::inTaskWithOptions(
      kernel_task, static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
      4096, 4096);
  if (!gate || !bounceMem || !admaMem) {
    IOLog("NativeEmmc: buffer allocation failed\n");
    return false;
  }
  IOByteCount bLen = 0, aLen = 0;
  bouncePhys = bounceMem->getPhysicalSegment(0, &bLen);
  admaPhys   = admaMem->getPhysicalSegment(0, &aLen);
  if (!bouncePhys || !admaPhys || bLen < kBounceBytes || aLen < 4096) {
    IOLog("NativeEmmc: physical segment lookup failed\n");
    return false;
  }

  // Probe eMMC using PIO first; fall back to 64-bit ADMA2 automatically if PIO fails.
  uint8_t secBuf[kSectorSize];
  uint8_t extCsd[kSectorSize];
  memset(secBuf, 0, sizeof(secBuf));
  memset(extCsd, 0, sizeof(extCsd));

  useAdma = false;
  IOReturn rc = xferPio(17, 1, 1, true, secBuf);
  if (rc != kIOReturnSuccess || memcmp(secBuf, "EFI PART", 8) != 0) {
    IOLog("NativeEmmc: PIO LBA1 rc=0x%x sig=%02x%02x%02x%02x -> trying 64-bit ADMA2\n",
          rc, secBuf[0], secBuf[1], secBuf[2], secBuf[3]);
    memset(secBuf, 0, sizeof(secBuf));
    useAdma = true;
    rc = xferAdma(17, 1, 1, true, secBuf);
    if (rc != kIOReturnSuccess || memcmp(secBuf, "EFI PART", 8) != 0) {
      IOLog("NativeEmmc: ADMA2 LBA1 failed rc=0x%x sig=%02x%02x%02x%02x\n",
            rc, secBuf[0], secBuf[1], secBuf[2], secBuf[3]);
      return false;
    }
  }

  // Extract total capacity from GPT AlternateLBA (+1) and cross-check with CMD8 EXT_CSD SEC_COUNT.
  uint64_t altLba = 0;
  memcpy(&altLba, secBuf + 32, sizeof(altLba));
  if (altLba >= 1024) capacity = altLba + 1;

  if (doXfer(8, 0, 1, true, extCsd) == kIOReturnSuccess) {
    uint32_t secCount = 0;
    memcpy(&secCount, extCsd + 212, sizeof(secCount));
    if (secCount >= 1024) capacity = static_cast<uint64_t>(secCount);
  }
  if (capacity < 1024) {
    IOLog("NativeEmmc: invalid capacity %llu\n", static_cast<unsigned long long>(capacity));
    return false;
  }

  uint32_t rwArg = 0;
  if (PE_parse_boot_argn("emmc-rw", &rwArg, sizeof(rwArg)) && rwArg == 1) {
    writable = true;
  }

  // Report solid-state medium characteristics for XNU / APFS.
  if (OSDictionary *chars = OSDictionary::withCapacity(1)) {
    if (OSString *ssd = OSString::withCString(kIOPropertyMediumTypeSolidStateKey)) {
      chars->setObject(kIOPropertyMediumTypeKey, ssd);
      ssd->release();
    }
    setProperty(kIOPropertyDeviceCharacteristicsKey, chars);
    chars->release();
  }

  online = true;
  native_emmc_sectors = capacity;
  native_emmc_dma_mode = useAdma ? 1U : 0U;
  native_emmc_ready = 1U;

  IOLog("NativeEmmc: ONLINE! mode=%s sectors=%llu (%llu MiB) rw=%u gpt=EFI_PART\n",
        useAdma ? "ADMA2-64" : "PIO",
        static_cast<unsigned long long>(capacity),
        static_cast<unsigned long long>((capacity * kSectorSize) >> 20),
        writable ? 1U : 0U);

  registerService();
  return true;
}

IOReturn NativeEmmc::doAsyncReadWrite(IOMemoryDescriptor *buffer, UInt64 block, UInt64 count,
                                      IOStorageAttributes *, IOStorageCompletion *completion)
{
  if (!buffer || !completion || !completion->action || !count || block >= capacity ||
      count > capacity - block || count > UINT64_MAX / kSectorSize ||
      buffer->getLength() < count * kSectorSize) {
    return kIOReturnBadArgument;
  }

  bool isRead = (buffer->getDirection() == kIODirectionIn);
  if (!isRead) {
    if (!writable) {
      completion->action(completion->target, completion->parameter, kIOReturnNotWritable, 0);
      return kIOReturnSuccess;
    }
    // Hard write fence: NEVER permit writes outside lavender userdata (mmcblk0p66)!
    if (block < kUserdataFirstLba || count > kUserdataCount ||
        block - kUserdataFirstLba > kUserdataCount - count) {
      IOLog("NativeEmmc: BLOCKED out-of-userdata write lba=%llu count=%llu\n",
            static_cast<unsigned long long>(block), static_cast<unsigned long long>(count));
      completion->action(completion->target, completion->parameter, kIOReturnNotWritable, 0);
      return kIOReturnSuccess;
    }
  }

  uint64_t totalBytes = count * kSectorSize;
  uint64_t doneBytes  = 0;
  IOReturn result     = kIOReturnNotReady;
  uint8_t *scratch    = static_cast<uint8_t *>(bounceMem->getBytesNoCopy());

  IOLockLock(gate);
  while (online && doneBytes < totalBytes) {
    uint64_t remBlocks = (totalBytes - doneBytes) / kSectorSize;
    uint32_t chunkBlks = static_cast<uint32_t>(remBlocks > kMaxBlocksPerXfer ? kMaxBlocksPerXfer : remBlocks);
    uint32_t chunkBytes = chunkBlks * kSectorSize;
    uint64_t curLba = block + doneBytes / kSectorSize;
    if (curLba > 0xFFFFFFFFULL) {
      result = kIOReturnBadArgument;
      break;
    }

    if (!isRead) {
      if (buffer->readBytes(doneBytes, scratch, chunkBytes) != chunkBytes) {
        result = kIOReturnIOError;
        break;
      }
      uint8_t cmd = (chunkBlks > 1) ? 25U : 24U;
      result = doXfer(cmd, static_cast<uint32_t>(curLba), chunkBlks, false, scratch);
      if (result != kIOReturnSuccess) {
        __atomic_fetch_add(&native_emmc_errors, 1, __ATOMIC_RELAXED);
        break;
      }
      __atomic_fetch_add(&native_emmc_writes, chunkBlks, __ATOMIC_RELAXED);
    } else {
      uint8_t cmd = (chunkBlks > 1) ? 18U : 17U;
      result = doXfer(cmd, static_cast<uint32_t>(curLba), chunkBlks, true, scratch);
      if (result != kIOReturnSuccess) {
        __atomic_fetch_add(&native_emmc_errors, 1, __ATOMIC_RELAXED);
        break;
      }
      if (buffer->writeBytes(doneBytes, scratch, chunkBytes) != chunkBytes) {
        result = kIOReturnIOError;
        break;
      }
      __atomic_fetch_add(&native_emmc_reads, chunkBlks, __ATOMIC_RELAXED);
    }
    doneBytes += chunkBytes;
  }
  IOLockUnlock(gate);

  completion->action(completion->target, completion->parameter, result, doneBytes);
  return kIOReturnSuccess;
}

void NativeEmmc::stop(IOService *provider)
{
  online = false;
  IOBlockStorageDevice::stop(provider);
}

void NativeEmmc::free()
{
  online = false;
  if (bounceMem) { bounceMem->release(); bounceMem = nullptr; }
  if (admaMem)   { admaMem->release();   admaMem = nullptr; }
  if (hcMap)     { hcMap->release();     hcMap = nullptr; }
  if (hcMem)     { hcMem->release();     hcMem = nullptr; }
  if (cqMap)     { cqMap->release();     cqMap = nullptr; }
  if (cqMem)     { cqMem->release();     cqMem = nullptr; }
  if (gate)      { IOLockFree(gate);     gate = nullptr; }
  IOBlockStorageDevice::free();
}
