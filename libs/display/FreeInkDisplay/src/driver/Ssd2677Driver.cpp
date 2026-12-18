#include "Ssd2677Driver.h"

#include <BoardConfig.h>

#if FREEINK_DEVICE_PICCO || FREEINK_DEVICE_STICKY

#include <cstdio>
#include <cstring>

#include "../../include/FreeInkDisplay.h"  // PanelWindowProbe (development probe only)
#include "../lut/Ssd2677Luts.h"
#include "esp_heap_caps.h"

namespace freeink {
namespace {

struct InitCmd {
  uint8_t cmd;
  uint8_t len;
  uint8_t delayMs;
  bool waitBusy;
  uint8_t data[9];
};

// SE0400NQW47 init list (stock table at DROM 0x3c8246b4, run by FUN_4200b868).
constexpr InitCmd kPiccoInit[] = {
    {0x00, 2, 10, false, {0x27, 0x09}},
    {0x83, 9, 0, false, {0x00, 0x00, 0x03, 0x1F, 0x00, 0xC8, 0x02, 0xA8, 0x01}},
    {0x01, 6, 0, false, {0x07, 0xF0, 0x22, 0x20, 0x78, 0x22}},
    {0x06, 4, 0, false, {0x0F, 0x8B, 0x93, 0xC1}},
    {0xE7, 1, 0, false, {0xC1}},
    {0x50, 1, 0, false, {0x77}},
    {0x62, 8, 0, false, {0x98, 0x98, 0x98, 0x75, 0xCA, 0xB2, 0x98, 0x7E}},
    {0xE0, 1, 0, false, {0x10}},
    {0x65, 4, 0, false, {0x00, 0x00, 0x00, 0x00}},
    {0x30, 1, 0, false, {0x04}},
    {0x82, 1, 0, false, {0x28}},
    {0xE9, 1, 0, false, {0x01}},
};

// Sticky SSD2677 init list (Seeed stock v1.2.0, ssd2677_init_otp, table at DROM
// 0x3c292494). No LUT upload: waveforms come from OTP (see latchOtpWaveform).
constexpr InitCmd kStickyInit[] = {
    {0x00, 2, 0, true, {0x2F, 0x0E}},
    {0x06, 4, 0, false, {0x0F, 0x8B, 0x93, 0xC1}},
    {0xE7, 1, 0, false, {0xC1}},
    {0x30, 1, 0, false, {0x08}},
    {0x50, 1, 0, false, {0x77}},
    {0x62, 8, 0, false, {0x76, 0x76, 0x76, 0x5A, 0x9D, 0x8A, 0x76, 0x62}},
    {0x61, 4, 0, false, {0x03, 0x20, 0x02, 0xA8}},
    {0xE0, 1, 0, false, {0x10}},
    {0x65, 4, 0, false, {0x00, 0x00, 0x00, 0x00}},
    {0xE9, 1, 0, true, {0x01}},
};

// Stock's OTP waveform codes (0xE6) for 21..30 C: full 0xEE, partial 0x19.
// Fixed room-temperature bucket. Stock reads the panel temperature
// (CMD 0x40, a half-duplex read the shared SPI bus can't do mid-run) and picks
// E8/EB/EE/F1 and 08/0F/19/23 by <11/11-20/21-30/>=31 C.
constexpr uint8_t OTP_FULL_ROOM = 0xEE;
constexpr uint8_t OTP_FAST_ROOM = 0x19;
constexpr uint8_t OTP_GRAY_ROOM = 0xFA;  // stock: 0xF1 at 15 C and below, else 0xFA
// Sticky text AA: stock has none for this panel, so the overlay pass uploads the
// Picco SE0400NQW47's stock AA waveform (slot 5) over the latched OTP one. It
// was tuned for the Picco's glass, not the Sticky's.
constexpr const unsigned char* kStickyAaLut = lut_picco_se0400_gray;
// Never a stock OTP code: makes the next latch re-run reset + init.
constexpr uint8_t LATCH_REINIT = 0xFF;

bool isSticky() {
#if FREEINK_DEVICE_STICKY
  return BoardConfig::ACTIVE.board == BoardConfig::Board::Sticky;
#else
  return false;
#endif
}

constexpr uint8_t CMD_DATA = 0x10;
constexpr uint8_t CMD_LUT = 0x20;
constexpr uint8_t CMD_POWER_ON = 0x04;
constexpr uint8_t CMD_POWER_OFF = 0x02;
constexpr uint8_t CMD_REFRESH = 0x12;
constexpr uint8_t CMD_DEEP_SLEEP = 0x07;
constexpr uint16_t LUT_LEN = 535;

// 8 pixels of old + new -> two bytes of 2-bit pixels, old in the high bit,
// MSB-first (stock FUN_422869b4).
inline void packPixels(uint8_t oldByte, uint8_t newByte, uint8_t* out) {
  // Spread four bits into the even positions. A 16-byte flash table replaces
  // eight per-pixel shifts for every framebuffer byte, preserving wire order.
  static constexpr uint8_t spread[] = {0x00, 0x01, 0x04, 0x05, 0x10, 0x11, 0x14, 0x15,
                                       0x40, 0x41, 0x44, 0x45, 0x50, 0x51, 0x54, 0x55};
  out[0] = static_cast<uint8_t>((spread[oldByte >> 4] << 1) | spread[newByte >> 4]);
  out[1] = static_cast<uint8_t>((spread[oldByte & 15] << 1) | spread[newByte & 15]);
}

// 6-bit LUT count: value bits 0..5 on byte bits 4,7,6,1,0,3, active-low.
inline int lutCount(uint8_t v) {
  static constexpr uint8_t bits[6] = {4, 7, 6, 1, 0, 3};
  int n = 0;
  for (int i = 0; i < 6; ++i) n |= ((~v >> bits[i]) & 1) << i;
  return n;
}

}  // namespace

int ssd2677LutDose(const unsigned char* lut, unsigned table) {
  // Level byte, active-low: white drive on bits 5/3/1, black on bits 2/0/6 (see Ssd2677Luts.h).
  static constexpr uint8_t white[3] = {5, 3, 1}, black[3] = {2, 0, 6};
  int dose = 0;
  for (unsigned group = 0; group < 8; ++group) {
    const unsigned char* g = lut + 7 + table * 88 + group * 11;
    int net = 0;
    for (unsigned phase = 0; phase < 8; ++phase) {
      if (phase % 4 == 3) continue;
      const uint8_t levels = pgm_read_byte(&g[1 + phase / 4]);
      const int frames = lutCount(pgm_read_byte(&g[3 + phase]));
      if (!((levels >> black[phase % 4]) & 1)) net += frames;
      if (!((levels >> white[phase % 4]) & 1)) net -= frames;
    }
    dose += net * lutCount(pgm_read_byte(&g[0]));
  }
  return dose;
}

uint32_t Ssd2677Driver::spiHz() const {
  return BoardConfig::ACTIVE.displaySpiHz != 0 ? BoardConfig::ACTIVE.displaySpiHz : 20000000;
}

PanelGeometry Ssd2677Driver::geometry() const {
  const uint16_t w = BoardConfig::ACTIVE.displayWidth;
  const uint16_t h = BoardConfig::ACTIVE.displayHeight;
  return {w, h, static_cast<uint16_t>(w / 8), static_cast<uint32_t>(w / 8) * h};
}

void Ssd2677Driver::initPanel(EpdBus& bus) {
  if (isSticky()) {
    // Stock reset: RST low 20 ms, then 10 ms before talking to the panel.
    const int8_t rst = bus.pins().rst;
    digitalWrite(rst, LOW);
    delay(20);
    digitalWrite(rst, HIGH);
    delay(10);
  } else {
    bus.reset();
  }
  bus.waitBusy(" SSD2677 reset");
  const InitCmd* list = isSticky() ? kStickyInit : kPiccoInit;
  const size_t count = isSticky() ? sizeof(kStickyInit) / sizeof(kStickyInit[0]) : sizeof(kPiccoInit) / sizeof(kPiccoInit[0]);
  for (size_t i = 0; i < count; ++i) {
    const InitCmd& c = list[i];
    bus.cmd(c.cmd);
    bus.data(c.data, c.len);
    if (c.delayMs) delay(c.delayMs);
    if (c.waitBusy) bus.waitBusy(" SSD2677 init");
  }
  // Sticky's final command already waits for completion. Keep the final
  // wait for init tables without a per-command wait on their last entry.
  if (!list[count - 1].waitBusy) bus.waitBusy(" SSD2677 init");
  _needsPowerOn = true;
  _latchedWaveform = 0;
  _imageRetained = false;
}

// Sticky: select the OTP waveform for the next frame (stock
// ssd2677_latch_*_waveform). Stock re-runs reset + init whenever the waveform
// changes, then latches it before the frame data.
void Ssd2677Driver::latchOtpWaveform(EpdBus& bus, uint8_t code) {
  if (_latchedWaveform != 0 && _latchedWaveform != code) initPanel(bus);
  bus.cmd(0xE0);
  bus.data(0x12);
  bus.cmd(0xE6);
  bus.data(code);
  bus.cmd(0xA5);
  bus.waitBusy(" SSD2677 latch");
  delay(10);
  _latchedWaveform = code;
}

void Ssd2677Driver::begin(EpdBus& bus) {
  initPanel(bus);
  const PanelGeometry g = geometry();
  _textAa.allocate(true, g.widthBytes, g.height);

  _needsInitialFull = true;
  _glassUnknown = true;
  _grayPending = _grayMaskReady = false;
  // Retained old-plane: this panel takes old+new as one 2bpp burst, so the old
  // plane must exactly equal what is physically on the glass. The host can't
  // supply it — CrossPoint builds single-buffer (EINK_DISPLAY_SINGLE_BUFFER_MODE),
  // so `prev` is always null — so the driver keeps its own, exactly like stock
  // (its old buffer at obj+0x1020). Seed it white (0xFF), matching stock's
  // FUN_4200b07c(obj, 0xFF) in panel begin, so the first full clears any image.
  const uint32_t size = geometry().bufferSize;
  if (!_old) _old = static_cast<uint8_t*>(heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (_old) memset(_old, 0xFF, size);
}

void Ssd2677Driver::display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  (void)prev;  // unused: single-buffer host passes null; we track our own old plane
  _textAa.invalidate();
  _imageRetained = false;
  // First paint after init clears the panel with the full waveform (stock forces
  // mode 0 on the first frame).
  if (_needsInitialFull) mode = RefreshMode::Full;
  // Gray pixels left by the last gray pass start opposite their target so the
  // differential waveform drives each of them.
  if (_grayPending && _old && _lsb) {
    for (uint32_t i = 0; i < geometry().bufferSize; ++i)
      _old[i] = (_old[i] & ~_lsb[i]) | (~fb[i] & _lsb[i]);
  }
  _grayPending = false;
  if (isSticky()) {
    // OTP waveforms: a full refresh sends old == new (every pixel driven to its
    // level) and powers off; a fast one diffs against the retained old plane
    // and keeps the rails on (stock).
    // Differential refresh needs a real previous frame. On allocation failure,
    // send old == new with the full waveform so black pixels can still clear.
    const bool fast = mode == RefreshMode::Fast && _old != nullptr;
    latchOtpWaveform(bus, fast ? OTP_FAST_ROOM : OTP_FULL_ROOM);
    sendPacked(bus, fast ? _old : fb, fb);
    powerAndRefresh(bus, !fast || turnOff);
    if (_old) memcpy(_old, fb, geometry().bufferSize);
    _needsInitialFull = false;
    return;
  }
  // Old plane = our retained last-displayed frame (seeded white in begin). A
  // differential refresh needs old to match the glass; without this the panel
  // would see old==new on every incremental update and move nothing (the whole
  // reason non-full frames ghosted). _old == nullptr (alloc failed) falls back to
  // an all-white old plane in sendPacked.
  if (!_old) mode = RefreshMode::Full;
  // The first frame after a book page still erases reading-depth blacks, so it
  // keeps the reading waveform (reader menu, footnotes over a page).
  const bool reading = _readerRefresh || _afterReader;
  _afterReader = _readerRefresh;
  // BOOX presents book pages and UI screen redraws with mode 2 and powers off;
  // only small interaction updates (highlight moves) use mode 3 with the rails on.
  // A redraw changes over 1/8 of the frame.
  const uint32_t size = geometry().bufferSize;
  if (_glassUnknown && _old) {
    // First paint after begin(): the glass holds whatever was shown before
    // (the sleep screen after a wake), not the white the old plane is seeded
    // with. Clean to white first, with every pixel taken as black so each one
    // gets the white drive; the paint below then starts from white.
    memset(_old, 0x00, size);
    sendPacked(bus, _old, nullptr);
    refreshWith(bus, lut_picco_se0400_full, true);
    memset(_old, 0xFF, size);
  }
  _glassUnknown = false;
  bool redraw = reading;
  if (mode == RefreshMode::Fast && !redraw && _old) {
    uint32_t changed = 0;
    for (uint32_t i = 0; i < size; ++i) changed += _old[i] != fb[i];
    redraw = changed > size / 8;
  }
  // Undriven blacks fade: on a dark background erased white text shows as deeper
  // black, and in UI dither old dots show through. Drive every black pixel as
  // white-to-black so old and fresh black match. In light mode only on UI redraws,
  // and only where the frame changed: re-driving static text and reader pages
  // builds up ghosts.
  if (mode == RefreshMode::Fast && (_darkBackground || (redraw && !reading)) && _old) {
    for (uint32_t i = 0; i < size; ++i)
      if (_darkBackground || _old[i] != fb[i]) _old[i] |= static_cast<uint8_t>(~fb[i]);
  }
  // Real old plane for every mode: old == new gives each pixel the no-change drive.
  sendPacked(bus, _old, fb);
  const auto* fastLut = redraw ? lut_picco_se0400_fast : lut_picco_se0400_mode3;
  const bool keepPower = mode == RefreshMode::Fast && !redraw;
  refreshWith(bus, mode == RefreshMode::Fast ? fastLut : lut_picco_se0400_full, !keepPower);
  if (_old) memcpy(_old, fb, size);  // new becomes old for the next frame
  _needsInitialFull = false;
}

void Ssd2677Driver::sendPacked(EpdBus& bus, const uint8_t* hi, const uint8_t* lo, bool exclusive) {
  const PanelGeometry g = geometry();
  static uint8_t chunk[1024];
  // The Sticky panel scans rows bottom-to-top relative to the framebuffer
  // (stock mirrors in software); the Picco takes them in order.
  const bool reversed = isSticky();
  bus.cmd(CMD_DATA);
  auto txn = bus.beginTxn();
  uint16_t n = 0;
  for (uint16_t r = 0; r < g.height; ++r) {
    const uint32_t row = static_cast<uint32_t>(reversed ? g.height - 1 - r : r) * g.widthBytes;
    for (uint16_t xb = 0; xb < g.widthBytes; ++xb) {
      // A null plane is all white (0xFF), stock's begin-time seed.
      const uint8_t low = lo ? lo[row + xb] : 0xFF;
      const uint8_t high = hi ? hi[row + xb] : 0xFF;
      packPixels(exclusive ? static_cast<uint8_t>(high & ~low) : high, low, &chunk[n]);
      n += 2;
      if (n == sizeof(chunk)) {
        txn.writeBytes(chunk, n);
        n = 0;
      }
    }
  }
  if (n) txn.writeBytes(chunk, n);
}

void Ssd2677Driver::powerOffBetweenFrames(EpdBus& bus) {
  if (_needsPowerOn) return;
  bus.cmd(CMD_POWER_OFF);
  bus.data(0x00);
  bus.waitBusy(" SSD2677 power off");
  _needsPowerOn = true;
}

void Ssd2677Driver::powerOn(EpdBus& bus) {
  if (_needsPowerOn) {
    bus.cmd(CMD_POWER_ON);
    bus.waitBusy(" SSD2677 power on");
    _needsPowerOn = false;
  }
}

void Ssd2677Driver::powerAndRefresh(EpdBus& bus, bool turnOff) {
  powerOn(bus);
  bus.cmd(CMD_REFRESH);
  bus.data(0x00);
  bus.waitRefreshComplete("refresh");
  if (turnOff) powerOffBetweenFrames(bus);
}

void Ssd2677Driver::refreshWith(EpdBus& bus, const unsigned char* lut, bool turnOff) {
  bus.cmd(CMD_LUT);
  bus.data(lut, LUT_LEN);
  powerAndRefresh(bus, turnOff);
}

bool Ssd2677Driver::ensureLsb() {
  if (!_lsb) _lsb = static_cast<uint8_t*>(heap_caps_malloc(geometry().bufferSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  return _lsb != nullptr;
}

void Ssd2677Driver::copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) {
  (void)bus;
  if (_textAa.active()) { _textAa.stage(0, lsb, 0, geometry().height); return; }
  if (!lsb) return;
  _imageRetained = false;
  if (!_absoluteGray) ensureLsb();
  _grayMaskReady = false;
  if (_lsb) memcpy(_lsb, lsb, geometry().bufferSize);
}

void Ssd2677Driver::beginGrayscale(EpdBus& bus, const uint8_t* fb, GrayscaleMode mode, RefreshMode fallback,
                                   bool turnOff) {
  _imageRetained = false;
  if (mode == GrayscaleMode::Overlay && _readerRefresh && _textAa.ready()) {
    // The page is presented by displayGray; only a clean needs its own refresh.
    if (fallback != RefreshMode::Fast || _needsInitialFull) display(bus, fb, nullptr, fallback, false);
    _absoluteGray = false;
    _textAa.begin(fb);
    return;
  }
  _textAa.invalidate();
  _absoluteGray = mode == GrayscaleMode::Absolute;
  if (_absoluteGray) {
    _grayPending = false;
    // The caller still has the B/W base here. On allocation failure display it
    // before the renderer reuses its framebuffer for the two image planes.
    if ((!isSticky() && !_old) || !ensureLsb()) display(bus, fb, nullptr, RefreshMode::Full, true);
    return;
  }
  if (isSticky() && mode == GrayscaleMode::Overlay && fallback == RefreshMode::Fast && !_needsInitialFull && _old) {
    // Give every incoming ink pixel the stock white-to-black pulse, even if
    // the last B/W base called it black before AA lightened it. For incoming
    // white, keep the real prior bit so old ink clears and blank paper holds.
    // The synchronous display below replaces this transition mask with fb.
    const uint32_t size = geometry().bufferSize;
    for (uint32_t i = 0; i < size; ++i) _old[i] |= static_cast<uint8_t>(~fb[i]);
  }
  displayGrayscaleBase(bus, fb, fallback, turnOff);
}

void Ssd2677Driver::copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) {
  if (_textAa.active()) { _textAa.stage(1, msb, 0, geometry().height); return; }
  if (!msb || !_lsb) return;
  if (_absoluteGray) {
    if (isSticky()) {
      latchOtpWaveform(bus, OTP_GRAY_ROOM);
      sendPacked(bus, msb, _lsb);
    } else if (_old) {
      // Stock powers on before the image upload. Stage it until presentation
      // so cancellation during plane upload never leaves the rails on. The MSB
      // approximates the new B/W state. Force a full refresh even on cancellation
      // because the previous B/W history is no longer available.
      memcpy(_old, msb, geometry().bufferSize);
      _needsInitialFull = true;
    }
    return;
  }
  // Sticky: the B/W base latched an OTP waveform (E0 12 / E6 / A5). Re-run reset
  // + init so the gray LUT runs from the same controller state as on the Picco,
  // which never latches one. Reset leaves the glass as it is.
  if (isSticky()) initPanel(bus);
  // Stock (0x4228b030): MSB mask in the high bit, LSB mask in the low bit.
  // The Picco's stock AA powers on before the upload (0x4200bad0).
  if (!isSticky()) powerOn(bus);
  // lut_picco_se0400_gray (both boards) lightens code 01 by 3 frames and code
  // 10 by 4 and leaves code 11 undriven. Dark pixels set both masks, so they
  // go out as 01; light pixels (MSB only) stay 10.
  sendPacked(bus, msb, _lsb, true);
  if (!isSticky()) {
    // The vendor retains the MSB mask to correct the next B/W transition.
    memcpy(_lsb, msb, geometry().bufferSize);
    _grayMaskReady = true;
  }
}

bool Ssd2677Driver::displayGrayscaleWindow(EpdBus& bus, const uint8_t* fb, uint16_t x, uint16_t y, uint16_t w,
                                           uint16_t h) {
  if (!canUpdateGrayscaleWindow() || !_textAa.beginWindow(fb, x, y, w, h)) return false;
  displayGray(bus, fb, /*turnOff=*/true, nullptr, /*factoryMode=*/false);
  return _textAa.onPanel();
}

void Ssd2677Driver::displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut,
                                bool factoryMode) {
  (void)lut;
  (void)factoryMode;
  if (_textAa.active()) {
    if (!_textAa.compose()) { _textAa.invalidate(); _needsInitialFull = true; return; }
    // Text codes: white plane in the high bit, gray / driven-white plane in the low bit.
    // Sticky: a latched OTP waveform is cleared by reset + init before a RAM
    // table runs, as for its overlay AA. The Picco powers on before the upload.
    if (!isSticky()) powerOn(bus);
    else if (_latchedWaveform != 0 && _latchedWaveform != LATCH_REINIT) initPanel(bus);
    sendPacked(bus, _textAa.high(), _textAa.low());
    refreshWith(bus, lut_picco_se0400_text, true);  // stock reader pages power off
    if (isSticky()) _latchedWaveform = LATCH_REINIT;
    const auto* text = lut_picco_se0400_text;
    _textAa.finish(ssd2677LutDose(text, 1), ssd2677LutDose(text, 2), ssd2677LutDose(text, 3), ssd2677LutDose(text, 4));
    // B/W history: the page's base, with its gray pixels flagged so the next
    // B/W frame drives each of them to its target.
    const uint32_t size = geometry().bufferSize;
    if (_old) memcpy(_old, _textAa.base(), size);
    if (_old && ensureLsb()) {
      _textAa.writeGrayMask(_lsb);
      _grayPending = true;
    } else {
      _needsInitialFull = true;
    }
    _grayMaskReady = false;
    _afterReader = true;  // the next B/W frame erases reading-depth ink
    return;
  }
  if (_absoluteGray) {
    _absoluteGray = false;
    if (!_lsb || (!isSticky() && !_old)) return;  // beginGrayscale presented the B/W fallback.
    // Stock powers off after the image. The glass now holds gray a differential
    // refresh can't clear, so the next B/W frame is a full one.
    if (isSticky()) {
      powerAndRefresh(bus, true);
    } else {
      powerOn(bus);
      sendPacked(bus, _old, _lsb);
      refreshWith(bus, lut_picco_se0400_image, turnOff);
      _imageRetained = true;
    }
    _needsInitialFull = true;
    return;
  }
  if (isSticky()) {
    // Overlay (AA): the base is on the glass and the masks are in controller
    // RAM; nudge them gray with the uploaded AA waveform. That replaces the
    // latched OTP waveform, so the next frame re-runs init before latching.
    if (!_lsb) return;  // nothing staged; `fb` may hold a gray plane by now
    refreshWith(bus, kStickyAaLut, turnOff);
    _latchedWaveform = LATCH_REINIT;
    return;
  }
  if (!_lsb) {  // planes never staged: plain B/W
    // An inverted base is already on the glass; `fb` holds the logical frame.
    if (!_darkBackground) display(bus, fb, nullptr, RefreshMode::Full, turnOff);
    return;
  }
  refreshWith(bus, lut_picco_se0400_gray, true);
  _grayPending = _grayMaskReady;
  _grayMaskReady = false;
  // Preserve the base outside the gray mask; masked pixels are driven on the next frame.
}

#if FREEINK_DEVICE_PICCO
bool Ssd2677Driver::displayRetainedGrayscaleOverlay(EpdBus& bus, const uint8_t* fb, uint16_t x, uint16_t y,
                                                    uint16_t w, uint16_t h) {
  const PanelGeometry g = geometry();
  if (!_imageRetained || !w || !h || x >= g.width || y >= g.height || w > g.width - x || h > g.height - y)
    return false;
  // Resend the image planes with the rectangle's pixels taken from fb (black 00, white 11).
  powerOn(bus);
  bus.cmd(CMD_DATA);
  {
    static uint8_t chunk[1024];
    auto txn = bus.beginTxn();
    uint16_t n = 0;
    for (uint32_t i = 0; i < g.bufferSize; ++i) {
      uint8_t mask = 0;
      const uint16_t row = i / g.widthBytes;
      if (fb && row >= y && row < y + h) {
        const uint16_t column = (i % g.widthBytes) * 8;
        for (uint8_t bit = 0; bit < 8; ++bit)
          if (column + bit >= x && column + bit < x + w) mask |= 0x80 >> bit;
      }
      const uint8_t bw = fb ? fb[i] & mask : 0;
      packPixels((_old[i] & ~mask) | bw, (_lsb[i] & ~mask) | bw, &chunk[n]);
      n += 2;
      if (n == sizeof(chunk)) {
        txn.writeBytes(chunk, n);
        n = 0;
      }
    }
    if (n) txn.writeBytes(chunk, n);
  }
  refreshWith(bus, lut_picco_se0400_image, true);
  return true;
}

// ---------------------------------------------------------------------------
// Small-area refresh: UI feedback such as a key pressed on the on-screen keyboard and the letter it typed.
//
// The init list's window (0x83: sources 0..799, gates 200..680, flag 01) narrowed to a rectangle makes the
// controller drive only that rectangle. The CMD:EPDWIN probe proved it on the device (2026-12-14): a 48 x 44 block
// white to black and back, crisp, eight flips in a row at 148-149 ms BUSY each with about 0.9 ms of SPI, where a
// whole frame sends 96,000 bytes (59-70 ms idle, 200-280 ms with audio playing) before the same waveform. The
// sequence is the probe's: the window with flag 01 (00 does not work: it repeated the previous drive), only the
// rectangle's packed old/new bytes through 0x10, the stock mode3 table, refresh, BUSY, then the init window sent back,
// so every other path finds the controller as it always has. The rails stay on, as for any mode3 frame. Mode3 drives
// 10 frames where the redraw table drives 24, so a faint trace can stay where pixels flipped back and forth;
// redriveRegionOnNextRefresh() lets the host settle it with an ordinary refresh.
//
// The Picco takes framebuffer rows in order (sendPacked), so a framebuffer rectangle is the controller's own: x the
// source column, y the row, gate 200 + row. The Sticky mirrors its rows and has no 0x83 in its init list: it stays on
// the full path.
namespace {

constexpr uint8_t CMD_REGION_WINDOW = 0x83;
constexpr uint16_t kRegionGateFirst = 200;  // the init window's first gate: framebuffer row 0
static_assert(kPiccoInit[1].cmd == CMD_REGION_WINDOW, "kPiccoInit[1] is the init window");

void sendRegionWindow(EpdBus& bus, const uint8_t* bytes) {
  bus.cmd(CMD_REGION_WINDOW);
  bus.data(bytes, 9);
}

}  // namespace

bool Ssd2677Driver::canDisplayRegion() const {
  // Only from the state the probe ran in: a black-and-white frame of ours on the glass (nothing painted since begin()
  // and a full clean still owed are both refused), no gray or image pass on the glass or staged for one, no reading
  // waveform owed (a book page, and the frame after one, erase at reading depth), and light mode (on a dark background
  // display() re-drives every black pixel, which a window cannot).
  return !isSticky() && _old && !_glassUnknown && !_needsInitialFull && !_textAa.active() && !_grayPending &&
         !_grayMaskReady && !_absoluteGray && !_imageRetained && !_readerRefresh && !_afterReader && !_darkBackground;
}

bool Ssd2677Driver::displayRegion(EpdBus& bus, const uint8_t* fb, const uint16_t x, const uint16_t y, const uint16_t w,
                                  const uint16_t h, uint32_t* bytesSent) {
  if (bytesSent) *bytesSent = 0;
  const PanelGeometry g = geometry();
  if (!fb || !canDisplayRegion() || !w || !h || x >= g.width || y >= g.height || w > g.width - x ||
      h > g.height - y)
    return false;
  // Out to whole framebuffer bytes: eight sources, the probe's granularity.
  const uint16_t xb = x / 8;
  const uint16_t xbEnd = static_cast<uint16_t>((static_cast<uint32_t>(x) + w + 7) / 8);
  const uint16_t wb = static_cast<uint16_t>(xbEnd - xb);
  // Small feedback only. More than 1/8 of the panel is a frame's worth of change: display() takes it (with the
  // redraw table, powering off after, as stock does for redraws).
  if (static_cast<uint32_t>(wb) * 8 * h > static_cast<uint32_t>(g.width) * g.height / 8) return false;
  const uint32_t yEnd = static_cast<uint32_t>(y) + h;
  bool changed = false;
  for (uint32_t r = y; r < yEnd && !changed; ++r)
    changed = memcmp(fb + r * g.widthBytes + xb, _old + r * g.widthBytes + xb, wb) != 0;
  if (!changed) return true;  // the glass already shows it: nothing to drive
  _textAa.invalidate();       // as display() does for every black-and-white frame
  const uint16_t x0 = static_cast<uint16_t>(xb * 8);
  const uint16_t x1 = static_cast<uint16_t>(xbEnd * 8 - 1);
  const uint16_t gate0 = static_cast<uint16_t>(kRegionGateFirst + y);
  const uint16_t gate1 = static_cast<uint16_t>(kRegionGateFirst + yEnd);  // as the init's 680 for 480 rows
  const uint8_t window[9] = {static_cast<uint8_t>(x0 >> 8),    static_cast<uint8_t>(x0 & 0xFF),
                             static_cast<uint8_t>(x1 >> 8),    static_cast<uint8_t>(x1 & 0xFF),
                             static_cast<uint8_t>(gate0 >> 8), static_cast<uint8_t>(gate0 & 0xFF),
                             static_cast<uint8_t>(gate1 >> 8), static_cast<uint8_t>(gate1 & 0xFF),
                             0x01};
  sendRegionWindow(bus, window);
  // The rectangle's old (the glass) and new bytes, packed as sendPacked packs a frame, in one 0x10 burst. A key is
  // about 600 bytes, the text field about 7 KB: streamed through a small buffer, no allocation per key.
  static uint8_t chunk[512];
  bus.cmd(CMD_DATA);
  {
    auto txn = bus.beginTxn();
    uint16_t n = 0;
    for (uint32_t r = y; r < yEnd; ++r) {
      const uint32_t row = r * g.widthBytes;
      for (uint32_t b = xb; b < xbEnd; ++b) {
        packPixels(_old[row + b], fb[row + b], &chunk[n]);
        n += 2;
        if (n == sizeof(chunk)) {
          txn.writeBytes(chunk, n);
          n = 0;
        }
      }
    }
    if (n) txn.writeBytes(chunk, n);
  }
  bus.cmd(CMD_LUT);
  bus.data(lut_picco_se0400_mode3, LUT_LEN);
  powerOn(bus);
  bus.cmd(CMD_REFRESH);
  bus.data(0x00);
  bus.waitRefreshComplete("region refresh");
  sendRegionWindow(bus, kPiccoInit[1].data);
  // The glass now shows fb in the rectangle and nowhere else changed: the old plane follows for those bytes only.
  for (uint32_t r = y; r < yEnd; ++r) memcpy(_old + r * g.widthBytes + xb, fb + r * g.widthBytes + xb, wb);
  if (bytesSent) *bytesSent = static_cast<uint32_t>(wb) * 2 * h;
  return true;
}

void Ssd2677Driver::prepareRegion(EpdBus& bus) {
  if (canDisplayRegion()) powerOn(bus);
}

void Ssd2677Driver::redriveRegionOnNextRefresh(const uint8_t* fb, const uint16_t x, const uint16_t y, const uint16_t w,
                                               const uint16_t h) {
  const PanelGeometry g = geometry();
  if (!fb || !_old || isSticky() || !w || !h || x >= g.width || y >= g.height || w > g.width - x ||
      h > g.height - y)
    return;
  // The glass in the rectangle taken as the opposite of the frame about to be shown: display() then gives every pixel
  // there its whole transition, to black or to white (the tables drive nothing else), which settles what mode3's
  // shorter drive left. `fb` must be the frame the very next refresh shows, or a pixel that changes in between would
  // be left undriven.
  const uint16_t xb = x / 8;
  const uint16_t xbEnd = static_cast<uint16_t>((static_cast<uint32_t>(x) + w + 7) / 8);
  for (uint32_t r = y; r < static_cast<uint32_t>(y) + h; ++r) {
    const uint32_t row = r * g.widthBytes;
    for (uint32_t b = xb; b < xbEnd; ++b) _old[row + b] = static_cast<uint8_t>(~fb[row + b]);
  }
}
#endif

#if FREEINK_DEVICE_PICCO
// ---------------------------------------------------------------------------
// DEVELOPMENT PROBE ONLY (CrossFade's CMD:EPDWIN serial command). No display
// path reaches this.
//
// The question: does this controller refresh only a small rectangle when its
// 0x83 window is narrowed to it? The init entry reads like an UltraChip partial
// window: x start, x end, y start, y end (16 bits each, high byte first), then a
// flag byte. 00 00 03 1F 00 C8 02 A8 01 is sources 0..799 and gates 200..680 for
// the 480 rows, so a rectangle's rows go to gates 200 + y .. 200 + y + h, the
// same way. There is no datasheet: the probe sends only what the normal paths
// send (0x10 data, the stock mode3 table through 0x20, 0x04, 0x12) plus 0x83
// itself. LUT contents, voltages and timing registers are never touched, every
// window step sends the init window back before it returns, and the rails stay
// on as for any mode3 frame (UltraChip parts take window and data commands with
// the rails on; the stock code never sends 0x83 after init, so that much is new).
//   1  the normal full-frame mode3 path with the rectangle inverted (baseline)
//   2  window = the rectangle, flag 01; only its old/new bytes; mode3: restored
//   3  as 2 with flag 00: inverted again
//   4  "to black" stripes outside the rectangle written into the controller's
//      RAM (a full frame through the init window, no refresh), then a window
//      refresh of the rectangle with flag `probe.flag`: a stripe that darkens
//      was driven although it lies outside the window
//   6  cycle: `cycles` times a window refresh inverting the rectangle, then one restoring it, each with
//      `probe.flag`, each waiting for BUSY; ends restored, bookkeeping as after step 2
//   5  the init window, and the glass taken as unknown: the next refresh cleans
//      it to white and repaints the frame in full, so the old plane is true again
//      (the caller refreshes at once)
// The old plane follows what each step meant to show. Steps 2-4 may not have
// shown it, so they leave the next refresh a full one even if 5 is never run.
namespace {

constexpr uint8_t CMD_WINDOW = 0x83;
constexpr uint16_t kProbeGateFirst = 200;  // the init window's first gate (row 0)
static_assert(kPiccoInit[1].cmd == CMD_WINDOW, "kPiccoInit[1] is the init window");

// Rows [y, y + h), framebuffer bytes [xb, xb + wb) of old and new, packed as sendPacked does.
uint32_t probePack(uint8_t* out, const uint8_t* oldPlane, const uint8_t* newPlane, const uint16_t widthBytes,
                   const uint16_t xb, const uint16_t wb, const uint16_t y, const uint16_t h) {
  uint32_t n = 0;
  for (uint32_t r = y; r < static_cast<uint32_t>(y) + h; ++r) {
    const uint32_t row = r * widthBytes;
    for (uint32_t b = xb; b < static_cast<uint32_t>(xb) + wb; ++b) {
      packPixels(oldPlane[row + b], newPlane[row + b], &out[n]);
      n += 2;
    }
  }
  return n;
}

// The area inverted, or (invert false) made black.
void probeFill(uint8_t* plane, const uint16_t widthBytes, const uint16_t xb, const uint16_t wb, const uint16_t y,
               const uint16_t h, const bool invert) {
  for (uint32_t r = y; r < static_cast<uint32_t>(y) + h; ++r) {
    uint8_t* row = plane + r * widthBytes;
    for (uint32_t b = xb; b < static_cast<uint32_t>(xb) + wb; ++b) row[b] = invert ? static_cast<uint8_t>(~row[b]) : 0x00;
  }
}

// One 0x10 burst, timed apart from its packing.
void probeSend(EpdBus& bus, const char* what, const uint8_t* bytes, const uint32_t n, const uint32_t packUs,
               PanelWindowProbe& p) {
  const uint32_t t0 = micros();
  bus.cmd(CMD_DATA);
  {
    auto txn = bus.beginTxn();
    for (uint32_t at = 0; at < n;) {
      const uint16_t len = static_cast<uint16_t>(n - at < 4096 ? n - at : 4096);
      txn.writeBytes(bytes + at, len);
      at += len;
    }
  }
  if (p.burstCount < 2) {
    PanelWindowProbe::Burst& b = p.bursts[p.burstCount++];
    b.what = what;
    b.bytes = n;
    b.packUs = packUs;
    b.spiUs = micros() - t0;
  }
}

void probeWindow(EpdBus& bus, const uint8_t* bytes) {
  bus.cmd(CMD_WINDOW);
  bus.data(bytes, 9);
}

}  // namespace

bool Ssd2677Driver::debugWindowProbe(EpdBus& bus, PanelWindowProbe& p) {
  p.burstCount = 0;
  p.windowSent = false;
  p.stripeCount = 0;
  p.refreshed = false;
  p.lutUs = p.powerOnMs = p.busyMs = 0;
  p.cycleRefreshes = 0;
  p.cycleTotalMs = 0;
  p.note[0] = '\0';
  auto refuse = [&p](const char* why) {
    snprintf(p.note, sizeof(p.note), "%s", why);
    return false;
  };
  if (isSticky()) return refuse("not supported on this panel (the Sticky's SSD2677 has no 0x83 window)");
  if (p.step < 1 || p.step > 6) return refuse("no such step (1 to 6)");
  if (p.step == 5) {
    probeWindow(bus, kPiccoInit[1].data);
    _glassUnknown = true;
    _needsInitialFull = true;
    snprintf(p.note, sizeof(p.note), "init window sent; the next refresh cleans the glass and repaints it in full");
    return true;
  }
  const PanelGeometry g = geometry();
  if (!_old) return refuse("no old plane (its allocation failed at start-up)");
  if (_glassUnknown) return refuse("nothing painted since the panel started: open a screen first");
  if (_textAa.active() || _grayPending || _imageRetained)
    return refuse("gray on the glass: open a black-and-white screen first");
  if (!p.w || !p.h || p.x % 8 || p.w % 8 || p.x >= g.width || p.y >= g.height || p.w > g.width - p.x ||
      p.h > g.height - p.y)
    return refuse("the rectangle must lie inside the panel, x and w multiples of 8");
  const uint16_t xb = p.x / 8;
  const uint16_t wb = p.w / 8;
  if (p.step == 4) {
    // 8 rows over the rectangle's columns, 16 rows below it (above when there is no room): other gates. 16
    // columns beside it over its rows, 16 to its right (left): the same gates, other sources.
    if (p.y + p.h + 24 <= g.height) {
      const uint16_t s[4] = {p.x, static_cast<uint16_t>(p.y + p.h + 16), p.w, 8};
      memcpy(p.stripes[p.stripeCount++], s, sizeof(s));
    } else if (p.y >= 24) {
      const uint16_t s[4] = {p.x, static_cast<uint16_t>(p.y - 24), p.w, 8};
      memcpy(p.stripes[p.stripeCount++], s, sizeof(s));
    }
    if (p.x + p.w + 32 <= g.width) {
      const uint16_t s[4] = {static_cast<uint16_t>(p.x + p.w + 16), p.y, 16, p.h};
      memcpy(p.stripes[p.stripeCount++], s, sizeof(s));
    } else if (p.x >= 32) {
      const uint16_t s[4] = {static_cast<uint16_t>(p.x - 32), p.y, 16, p.h};
      memcpy(p.stripes[p.stripeCount++], s, sizeof(s));
    }
    if (!p.stripeCount) return refuse("no room for a stripe beside the rectangle");
  }
  const uint32_t size = g.bufferSize;
  auto* packed = static_cast<uint8_t*>(heap_caps_malloc(size * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  auto* next = static_cast<uint8_t*>(heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (!packed || !next) {
    heap_caps_free(packed);
    heap_caps_free(next);
    return refuse("no PSRAM for the probe's planes");
  }
  if (p.step == 4) {
    // The stripes into RAM: old as the glass, new black there and nowhere else. No refresh.
    memcpy(next, _old, size);
    for (uint8_t i = 0; i < p.stripeCount; ++i)
      probeFill(next, g.widthBytes, p.stripes[i][0] / 8, p.stripes[i][2] / 8, p.stripes[i][1], p.stripes[i][3], false);
    const uint32_t t = micros();
    const uint32_t n = probePack(packed, _old, next, g.widthBytes, 0, g.widthBytes, 0, g.height);
    probeSend(bus, "stripes into RAM (full frame, init window, no refresh)", packed, n, micros() - t, p);
  }
  // Every step: the rectangle inverted against the old plane.
  memcpy(next, _old, size);
  probeFill(next, g.widthBytes, xb, wb, p.y, p.h, true);
  if (p.step == 6) {
    // `next` is the rectangle inverted against _old. Alternate old=_old/new=next and old=next/new=_old, each as a
    // window refresh; _old itself is never changed, so the bookkeeping ends as after step 2 (glass = _old).
    const uint16_t xEnd = static_cast<uint16_t>(p.x + p.w - 1);
    const uint16_t gateStart = static_cast<uint16_t>(kProbeGateFirst + p.y);
    const uint16_t gateEnd = static_cast<uint16_t>(kProbeGateFirst + p.y + p.h);
    const uint8_t w[9] = {static_cast<uint8_t>(p.x >> 8),      static_cast<uint8_t>(p.x & 0xFF),
                          static_cast<uint8_t>(xEnd >> 8),     static_cast<uint8_t>(xEnd & 0xFF),
                          static_cast<uint8_t>(gateStart >> 8), static_cast<uint8_t>(gateStart & 0xFF),
                          static_cast<uint8_t>(gateEnd >> 8),   static_cast<uint8_t>(gateEnd & 0xFF),
                          p.flag};
    memcpy(p.window, w, sizeof(w));
    p.windowSent = true;
    const uint8_t cycles = p.cycles < 1 ? 1 : p.cycles > 12 ? 12 : p.cycles;
    const uint32_t tAll = millis();
    for (uint8_t i = 0; i < cycles * 2; ++i) {
      const uint8_t* oldP = (i & 1) ? next : _old;
      const uint8_t* newP = (i & 1) ? _old : next;
      const uint32_t t0 = micros();
      probeWindow(bus, p.window);
      const uint32_t n = probePack(packed, oldP, newP, g.widthBytes, xb, wb, p.y, p.h);
      bus.cmd(CMD_DATA);
      {
        auto txn = bus.beginTxn();
        for (uint32_t at = 0; at < n;) {
          const uint16_t len = static_cast<uint16_t>(n - at < 4096 ? n - at : 4096);
          txn.writeBytes(packed + at, len);
          at += len;
        }
      }
      bus.cmd(CMD_LUT);
      bus.data(lut_picco_se0400_mode3, LUT_LEN);
      const uint32_t spiUs = micros() - t0;
      powerOn(bus);
      const uint32_t tb = millis();
      bus.cmd(CMD_REFRESH);
      bus.data(0x00);
      bus.waitRefreshComplete("probe refresh");
      p.cycleSpiUs[i] = spiUs;
      p.cycleBusyMs[i] = millis() - tb;
      p.cycleRefreshes = static_cast<uint8_t>(i + 1);
      probeWindow(bus, kPiccoInit[1].data);
    }
    p.cycleTotalMs = millis() - tAll;
    p.refreshed = false;
    heap_caps_free(packed);
    heap_caps_free(next);
    _needsInitialFull = true;
    snprintf(p.note, sizeof(p.note), "ended restored (glass = old plane), init window back, rails on; next refresh is full");
    return true;
  }
  if (p.step == 1) {
    const uint32_t t = micros();
    const uint32_t n = probePack(packed, _old, next, g.widthBytes, 0, g.widthBytes, 0, g.height);
    probeSend(bus, "full frame", packed, n, micros() - t, p);
  } else {
    const uint16_t xEnd = static_cast<uint16_t>(p.x + p.w - 1);
    const uint16_t gateStart = static_cast<uint16_t>(kProbeGateFirst + p.y);
    const uint16_t gateEnd = static_cast<uint16_t>(kProbeGateFirst + p.y + p.h);  // as the init's 680 for 480 rows
    const uint8_t flag = p.flag;  // the caller sets each step's default (2: 01, 3: 00)
    const uint8_t w[9] = {static_cast<uint8_t>(p.x >> 8),      static_cast<uint8_t>(p.x & 0xFF),
                          static_cast<uint8_t>(xEnd >> 8),     static_cast<uint8_t>(xEnd & 0xFF),
                          static_cast<uint8_t>(gateStart >> 8), static_cast<uint8_t>(gateStart & 0xFF),
                          static_cast<uint8_t>(gateEnd >> 8),   static_cast<uint8_t>(gateEnd & 0xFF),
                          flag};
    memcpy(p.window, w, sizeof(w));
    probeWindow(bus, p.window);
    p.windowSent = true;
    const uint32_t t = micros();
    const uint32_t n = probePack(packed, _old, next, g.widthBytes, xb, wb, p.y, p.h);
    probeSend(bus, "rectangle only (window)", packed, n, micros() - t, p);
  }
  // refreshWith(lut_picco_se0400_mode3, false), timed by part: the rails stay on.
  uint32_t t = micros();
  bus.cmd(CMD_LUT);
  bus.data(lut_picco_se0400_mode3, LUT_LEN);
  p.lutUs = micros() - t;
  t = millis();
  powerOn(bus);
  p.powerOnMs = millis() - t;
  t = millis();
  bus.cmd(CMD_REFRESH);
  bus.data(0x00);
  bus.waitRefreshComplete("probe refresh");
  p.busyMs = millis() - t;
  p.refreshed = true;
  if (p.windowSent) probeWindow(bus, kPiccoInit[1].data);
  memcpy(_old, next, size);
  heap_caps_free(packed);
  heap_caps_free(next);
  if (p.step == 1) {
    snprintf(p.note, sizeof(p.note), "rails left on; the old plane follows the frame shown");
  } else {
    _needsInitialFull = true;
    snprintf(p.note, sizeof(p.note), "init window sent back, rails left on; the next refresh is a full one (step 5 cleans up)");
  }
  return true;
}
#endif

void Ssd2677Driver::cleanupGrayscaleBuffers(EpdBus& bus, const uint8_t* bw) {
  // A skipped text pass still owes the caller its deferred B/W page.
  if (_textAa.active()) display(bus, bw ? bw : _textAa.base(), nullptr, RefreshMode::Fast, true);
}

void Ssd2677Driver::deepSleep(EpdBus& bus) {
  _textAa.invalidate();
  powerOffBetweenFrames(bus);
  // Stock (FUN_4200b608): 0x07 with the 0xA5 check code.
  bus.cmd(CMD_DEEP_SLEEP);
  bus.data(0xA5);
  _needsPowerOn = true;
  _needsInitialFull = true;
}

PanelDriver& ssd2677Driver() {
  static Ssd2677Driver instance;
  return instance;
}

}  // namespace freeink

#endif  // FREEINK_DEVICE_PICCO || FREEINK_DEVICE_STICKY
