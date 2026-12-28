/* Scan POCSAG en RAM, sur les canaux mémoires enregistrés. */

#ifdef ENABLE_POCSAG

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "driver/bk4819.h"
#include "driver/bk4819-regs.h"
#include "driver/adc.h"
#include "driver/gpio.h"
#include "driver/keyboard.h"
#include "driver/st7565.h"
#include "driver/system.h"
#include "driver/backlight.h"
#include "external/printf/printf.h"
#include "ui/helper.h"
#include "ui/main.h"
#include "ui/status.h"
#include "ui/ui.h"
#include "board.h"
#include "frequencies.h"
#include "misc.h"
#include "radio.h"
#include "settings.h"
#include "helper/battery.h"
#include "ARMCM0.h"

#include "app/pocsag.h"

extern void SETTINGS_FetchChannelName(char *s, const uint16_t channel);

/* ============================================================
 * Constantes POCSAG
 * ============================================================ */
#define BIAS_CODE      2048u
#define FS             9600u
#define CYC_PER_SAMPLE (48000000u / FS)

#define HOUSE_EVERY    192u

#define BUSY_MAX       19200u
#define SYNC_SLOT      8u
#define REFRESH_SLOTS  40u
#define REDRAW_ON      1u
#define REDRAW_FRAME   2u

#define REG_2B      0x2B
#define REG_73      0x73
#define REG_48      0x48
#define REG_67      0x67    /* RSSI */

/* Chaque cadence possède son propre jeu de NSL seuils. */
#ifdef ENABLE_POCSAG_PA8
#define NSL         3u
#define POCSAG_RATE_COUNT 2u
#else
#define NSL         1u      /* le modem ne donne qu'une lecture des bits */
#define POCSAG_RATE_COUNT 1u
#endif
#define STEP_1200   8192u
#define DUP_1200    128u
#define STEP_512    3495u
#define DUP_512     300u
#define PLL_SHIFT   3

#define BAUD_1200   1200u
#define BAUD_512    512u
#define POCSAG_ALPHA_FREQ_MIN 17300000u
#define POCSAG_ALPHA_FREQ_MAX 17400000u

#define SYNC        0x7CD215D8u
#define IDLE        0x7A89C197u
#define GEN         0x769u
#define SYNC_ERR    3u
#define BATCH_WORDS 16u
#define HUNT        0xFFu
#define FUNC_NUMERIC 0u
#define AUTO_MIN_ALPHA   6u
#define AUTO_MIN_LETTERS 4u
#define AUTO_MARGIN      9
#define MSG_MAX     254u
#define GAP         0x7Fu
#define BAD_RUN     10u

#define POCSAG_MIN_MSG_LEN  10u

#define POCSAG_RAM __attribute__((section(".bss.pocsag_ram")))

/* Anti-doublon (mode standard) */
#define SEEN_SLOTS   8u
#define REPEAT_S     30u

/* Noms de capcodes (mode standard) */
/* Page longue (mode standard) */
#define PART_TEXT       64u
#define PAGE_FLAG_LONG  4u

static const char NUMERIC[16] = {'0','1','2','3','4','5','6','7','8','9','*','U',' ','-',')','('};
static const char ALPHA[128] = {
    /* 0x00-0x0F */ '@','A','B','C','D','E','F','G','H','I','J','K','L','M','N','O',
    /* 0x10-0x1F */ 'P','Q','R','S','T','U','V','W','X','Y','Z','[','\\',']','^','_',
    /* 0x20-0x2F */ ' ','!','"','#','$','%','&',0x27,'(',')','*','+',',','-','.','/',
    /* 0x30-0x3F */ '0','1','2','3','4','5','6','7','8','9',':',';','<','=','>','?',
    /* 0x40-0x4F */ '@','a','b','c','d','e','f','g','h','i','j','k','l','m','n','o',
    /* 0x50-0x5F */ 'p','q','r','s','t','u','v','w','x','y','z','{','|','}','~',0x7F,
    /* 0x60-0x6F */ 0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,
    /* 0x70-0x7F */ 0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F,0x7F
};

#define MAX_MSGS                 32u
#if defined(ENABLE_EEPROM_512K) && !defined(ENABLE_POCSAG_PA8)
/* 999 canaux : leur niveau de bruit prend 3 Ko, l'historique en rend 1,5 pour la pile */
#define POCSAG_POOL_SIZE         2560u
#else
#define POCSAG_POOL_SIZE         4096u
#endif

/* Layout texte */
#define CAPS_END        127u
#define ROW_CHARS       18u
#define CW_COMPACT      14u
#define ROWS            6u

/* Touches */
#define KEY_REPEAT_DELAY_MS   320u
#define KEY_REPEAT_PERIOD_MS   300u
#define KEY_DEBOUNCE_MAX_MS    40u

/* LED */
#define LED_ON_SCAN_MS        200u
#define LED_PERIOD_SCAN_MS    1000u
#define LED_ON_UNREAD_MS       100u
#define LED_PERIOD_UNREAD_MS   300u

/* ============================================================
 * Paramètres du scan
 * ============================================================ */
#define POCSAG_SETTLE_MS       8u
#define MODEM_SETTLE_MS        4u
#define SCAN_DRAW_MS           250u     /* modem : écran du scan 2 fois par seconde, pas à chaque canal */
#define POCSAG_DWELL_MIN_MS     40u
#define POCSAG_DWELL_MAX_MS    100u

#define POCSAG_RSSI_SKIP_MARGIN   4u
#define POCSAG_RSSI_CAL_CHANNELS 16u

#define POCSAG_LOCK_GOOD    24u
#define POCSAG_LOCK_RATIO   4u
#define POCSAG_SYNC_WAIT_MS 1500u
#define POCSAG_END_MS       600u
#define POCSAG_MAX_RX_MS    10000u

#define MS_SAMPLES(ms)  ((uint32_t)(ms) * (FS / 1000u))

/* ============================================================
 * Structures
 * ============================================================ */

typedef struct {
    uint32_t ric;
    uint32_t freq;
    uint16_t offset;
    uint16_t len;
    uint8_t  flags;
    uint8_t  _pad[3];
} page_t;

#define PAGE_FLAG_FUNC(f)    ((uint8_t)((f) & 3u))
#define PAGE_FLAG_ALPHA(a)   ((uint8_t)(((a) & 1u) << 2))
#define PAGE_FLAG_BAUD(b)    ((uint8_t)(((b) & 1u) << 3))
#define PAGE_FLAG_LONG_PG(l) ((uint8_t)(((l) & 1u) << PAGE_FLAG_LONG))

#define PAGE_GET_FUNC(p)     ((unsigned)((p)->flags & 3u))
#define PAGE_GET_ALPHA(p)    ((unsigned)(((p)->flags >> 2) & 1u))
#define PAGE_GET_BAUD(p)     ((unsigned)(((p)->flags >> 3) & 1u))
#define PAGE_GET_LONG(p)     ((unsigned)(((p)->flags >> PAGE_FLAG_LONG) & 1u))

static inline void page_set_func(page_t *p, unsigned f) {
    p->flags = (uint8_t)((p->flags & ~3u) | PAGE_FLAG_FUNC(f));
}
static inline void page_set_alpha(page_t *p, unsigned a) {
    p->flags = (uint8_t)((p->flags & ~(1u << 2)) | PAGE_FLAG_ALPHA(a));
}
static inline void page_set_baud(page_t *p, unsigned b) {
    p->flags = (uint8_t)((p->flags & ~(1u << 3)) | PAGE_FLAG_BAUD(b));
}
static inline void page_set_long(page_t *p, unsigned l) {
    p->flags = (uint8_t)((p->flags & ~(1u << PAGE_FLAG_LONG)) | PAGE_FLAG_LONG_PG(l));
}

typedef struct {
    int32_t  amp;
    int32_t  rprev, phase;
    uint32_t sr;
    uint32_t inv;
    uint32_t ric;
    uint32_t at;
    uint16_t len;
    uint8_t  num;
    uint8_t  nb;
    uint8_t  word;
    uint8_t  has;
    uint8_t  func;
    uint8_t  alpha;
    uint16_t alen;
    uint8_t  aacc, ana, ataint, actrl;
    /* champs standard (numérique) conservés */
    uint8_t  acc, na;
    uint8_t  taint;
    uint8_t  badrun;
    uint8_t  excuse;
    uint16_t ok;
    uint16_t nFixed;
    uint16_t nBad;
    uint16_t step;
    uint16_t dup;
    uint8_t  live;
    char     *text;
    char     *atext;
#ifndef ENABLE_POCSAG_PA8
    uint8_t  weak;                      /* page ouverte par une adresse corrigée de deux bits */
#endif
} sl_t;

typedef struct {
    uint16_t pool_head;
    uint16_t count;
    uint16_t head;
    uint16_t _pad;
} pocsag_hdr_t;

_Static_assert(sizeof(page_t) == 16u, "page_t doit faire 16 octets");

typedef struct {
    uint32_t hash;
    uint32_t at;
} seen_t;

/* ============================================================
 * État global
 * ============================================================ */
static sl_t          g_sl[POCSAG_RATE_COUNT][NSL] POCSAG_RAM;
static char          s_slPool[NSL * 2][MSG_MAX] POCSAG_RAM;
static char          s_buf[MSG_MAX] POCSAG_RAM;
static pocsag_hdr_t  g_hdr POCSAG_RAM;
static page_t        g_pages[MAX_MSGS] POCSAG_RAM;
static char          g_messagePool[POCSAG_POOL_SIZE] POCSAG_RAM;
static page_t        g_cur_page POCSAG_RAM;
static bool          g_cur_valid POCSAG_RAM;
static seen_t        g_seen[SEEN_SLOTS] POCSAG_RAM;

struct {
    uint8_t  prevKey, redraw;
    uint8_t  repKey;
    uint32_t repNext;
    uint32_t invalidAt;
    bool     keyDown;
    uint16_t cur;
    uint8_t  cw;
    uint8_t  showNames;
    uint8_t  refresh;
    uint8_t  top, lim;
    uint16_t nOk;
    uint8_t  led;
    bool     rxLocked;
    bool     rxLed;
    bool     inListen;
    uint16_t nSync;
    uint16_t busyFor;
    uint32_t n;
    uint32_t current_freq;
    uint16_t nCh, nHits;
    uint16_t current_channel;
    uint16_t candidateBaud;
    uint16_t lastGood, lastBad, lastQ;
    uint16_t nWords;
    uint8_t  battOk;
    uint16_t baud;
    uint16_t lastRssi;
    uint16_t rssiFloor;
    uint16_t rssiCalCount;
    bool     rssiFloorSet;
    bool     hasUnread;
    uint32_t ledNextMs;
    bool     audioOn;
    bool     audioActive;
    bool     showScan;
    bool     filterOn;
    bool     mikeMode;
    bool     alphaEnabled;
    bool     restartListen;
    sl_t     *sl;
} g POCSAG_RAM;

volatile bool g_pocsagScanStop POCSAG_RAM;

/* ============================================================
 * Helpers communs
 * ============================================================ */
static void *pocsag_memset(void *d, int c, size_t n) {
    uint8_t *p = d; while (n) p[--n] = (uint8_t)c; return d;
}
static void *pocsag_memcpy(void *d, const void *s, size_t n) {
    uint8_t *p = d; const uint8_t *q = s;
    while (n) { --n; p[n] = q[n]; } return d;
}
static bool pocsag_is_alnum(unsigned char c) {
    return ((unsigned)c | 32u) - (unsigned)'a' < 26u ||
           (unsigned)c - (unsigned)'0' < 10u;
}
static inline uint32_t pocsag_ticks_ms(void) {
    return gGlobalSysTickCounter * 10u;
}
static bool pocsag_freq_valid(uint32_t f) {
    return f >= 1400000u && f <= 116000000u;
}
static uint16_t pocsag_read_rssi(void) {
    return (uint16_t)(BK4819_ReadRegister((BK4819_REGISTER_t)REG_67) & 0x00FFu);
}

static void UI_DisplayClear(void) {
    memset(gStatusLine, 0, sizeof(gStatusLine));
    memset(gFrameBuffer, 0, sizeof(gFrameBuffer));
}

static void UI_StatusClear(void) {
    memset(gStatusLine, 0, sizeof(gStatusLine));
}

static void UI_PrintStringSmallBold(const char *text, uint8_t x, uint8_t y, uint8_t line) {
    (void)y;
    if (line == 0xFFu) {
        UI_PrintStringSmallBuffer(text, gStatusLine + x);
    } else {
        UI_PrintStringSmall(text, (uint8_t)(LCD_WIDTH + x), 0, line, 0);
    }
}

static void UI_PrintStringSmallBoldRight(const char *text, uint8_t right, uint8_t line) {
    const size_t width = 7u * strlen(text);
    const uint8_t x = (uint8_t)(right > width ? right - width : 0u);
    UI_PrintStringSmallBold(text, x, 0, line);
}

static void printFreq(char *s, uint32_t f) {
    sprintf(s, "%u.%05u", (unsigned)(f / 100000u), (unsigned)(f % 100000u));
}

void RemoveTrailZeros(char *s) {
    char *decimal = strchr(s, '.');
    if (decimal == NULL) return;
    char *end = s + strlen(s);
    while (end > decimal + 1 && end[-1] == '0') *--end = '\0';
    if (end > decimal && end[-1] == '.') *--end = '\0';
}

/* ============================================================
 * Anti-doublon & noms capcodes (mode standard)
 * ============================================================ */
static uint32_t pocsag_page_hash(uint32_t ric, unsigned func, const char *t, unsigned n) {
    uint32_t h = 0x811C9DC5u;
    for (unsigned s = 0; s < 4u; s++)
        h = (h ^ ((ric >> (s * 8u)) & 0xFFu)) * 0x01000193u;
    h = (h ^ (func & 0xFFu)) * 0x01000193u;
    for (unsigned i = 0; i < n; i++)
        h = (h ^ (uint8_t)t[i]) * 0x01000193u;
    return h | 1u;
}

static bool pocsag_page_repeat(uint32_t hash) {
    const uint32_t now_s = pocsag_ticks_ms() / 1000u;
    for (unsigned i = 0; i < SEEN_SLOTS; i++) {
        if (g_seen[i].hash == hash &&
            (uint32_t)(now_s - g_seen[i].at) <= REPEAT_S)
            return true;
    }
    unsigned oldest = 0, oldest_dt = 0;
    bool found = false;
    for (unsigned i = 0; i < SEEN_SLOTS; i++) {
        if (g_seen[i].hash == 0) { oldest = i; found = true; break; }
        uint32_t dt = (uint32_t)(now_s - g_seen[i].at);
        if (!found || dt > oldest_dt) { oldest_dt = dt; oldest = i; found = true; }
    }
    g_seen[oldest].hash = hash;
    g_seen[oldest].at   = now_s;
    return false;
}

static uint16_t pocsag_phys(unsigned k) {
    return (uint16_t)((g_hdr.head + k) % MAX_MSGS);
}

static void pocsag_page_load(unsigned k, page_t *p) {
    uint16_t phys = pocsag_phys(k);
    *p = g_pages[phys];
    if (p->len > MSG_MAX) p->len = MSG_MAX;
}

static void pocsag_page_store_phys(uint16_t phys, const page_t *p) {
    g_pages[phys] = *p;
}

static void pocsag_cur_load(void) {
    if (g_cur_valid || !g_hdr.count) return;
    if (g.cur >= g_hdr.count) g.cur = g_hdr.count - 1u;
    pocsag_page_load(g.cur, &g_cur_page);
    g_cur_valid = true;
}

static void pocsag_pool_io(uint16_t off, char *buf, unsigned n, bool write) {
    while (n) {
        unsigned chunk = n;
        if ((uint32_t)off + chunk > POCSAG_POOL_SIZE)
            chunk = (unsigned)(POCSAG_POOL_SIZE - off);
        if (write)
            pocsag_memcpy(&g_messagePool[off], buf, chunk);
        else
            pocsag_memcpy(buf, &g_messagePool[off], chunk);
        buf += chunk;
        off = 0;
        n -= chunk;
    }
}

static inline void pocsag_pool_read(uint16_t off, char *dst, unsigned n) {
    pocsag_pool_io(off, dst, n, false);
}

static inline void pocsag_pool_write(uint16_t off, const char *src, unsigned n) {
    pocsag_pool_io(off, (char *)src, n, true);
}

static void pocsag_page_remove(unsigned k) {
    for (; k + 1u < g_hdr.count; k++)
        g_pages[pocsag_phys(k)] = g_pages[pocsag_phys(k + 1u)];
    g_hdr.count--;
    g_cur_valid = false;
}

/* Réserve n octets. Les messages dont le texte occupait cette place sont retirés
 * de l'historique, sinon ils afficheraient le texte du nouveau. keep : message en
 * cours de remplacement, conservé; son rang est mis à jour. */
static uint16_t pocsag_pool_alloc(unsigned n, unsigned *keep) {
    if (n > POCSAG_POOL_SIZE) n = POCSAG_POOL_SIZE;
    if ((uint32_t)g_hdr.pool_head + n > POCSAG_POOL_SIZE)
        g_hdr.pool_head = 0;
    uint16_t off = g_hdr.pool_head;
    g_hdr.pool_head = (uint16_t)((off + n) % POCSAG_POOL_SIZE);
    for (unsigned k = 0; k < g_hdr.count; ) {
        const page_t *q = &g_pages[pocsag_phys(k)];
        if ((keep && *keep == k) || q->offset >= off + n || (unsigned)q->offset + q->len <= off) {
            k++;
            continue;
        }
        pocsag_page_remove(k);
        if (keep && k < *keep) (*keep)--;
    }
    return off;
}

static void pocsag_ram_wipe(void) {
    pocsag_memset(&g_hdr, 0, sizeof(g_hdr));
    pocsag_memset(g_pages, 0, sizeof(g_pages));
    pocsag_memset(g_messagePool, 0, sizeof(g_messagePool));
    g.cur = 0;
    g_cur_valid = false;
    pocsag_memset(g_seen, 0, sizeof(g_seen));
}

#ifdef ENABLE_POCSAG_PA8
/* ============================================================
 * Capture audio PA8/ADC_CH3 & compteur 48 MHz
 * ============================================================ */
static uint16_t pocsag_af_capture_sample(void) {
    unsigned guard = 1000u;                 /* jamais de blocage si l'ADC ne répond pas */
    ADC_Start();
    while (!ADC_CheckEndOfConversion(ADC_CH3) && --guard) {}
    return ADC_GetValue(ADC_CH3);
}

#define APP_CYC_HZ                 48000000u
#define APP_CYC_DIAGNOSTIC_WRAP_S  10u
#define APP_CYC_DIAGNOSTIC_START \
    (0u - APP_CYC_HZ * APP_CYC_DIAGNOSTIC_WRAP_S)
static uint32_t g_cyc_base POCSAG_RAM;

static uint32_t pocsag_cycles_raw(void) {
    uint32_t tick, val;
    do {
        tick = gGlobalSysTickCounter;
        val  = SysTick->VAL;
    } while (tick != gGlobalSysTickCounter);
    if (SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) {
        val = SysTick->VAL;
        tick++;
    }
    return tick * (SysTick->LOAD + 1u) + (SysTick->LOAD - val);
}
static uint32_t pocsag_cycles_48mhz(void) {
    return pocsag_cycles_raw() + g_cyc_base;
}

#endif

/* ============================================================
 * Scan & canaux
 * ============================================================ */
static uint32_t pocsag_channel_freq(uint16_t ch) {
    uint32_t freq = gMR_ChannelFrequencyAttributes[ch].Frequency;
    if (freq == 0xFFFFFFFFu || !pocsag_freq_valid(freq)) return 0u;
    return freq;
}

static uint16_t pocsag_channel_count(void) {
    static uint16_t cached = 0xFFFFu;
    if (cached != 0xFFFFu) return cached;
    uint16_t n = 0;
    for (uint16_t ch = MR_CHANNEL_FIRST; ch <= MR_CHANNEL_LAST; ch++) {
        if (pocsag_channel_freq(ch)) n++;
    }
    cached = n;
    return n;
}

static uint16_t pocsag_channel_at(uint16_t index) {
    uint16_t n = 0;
    for (uint16_t ch = MR_CHANNEL_FIRST; ch <= MR_CHANNEL_LAST; ch++) {
        if (!pocsag_channel_freq(ch)) continue;
        if (n++ == index) return ch;
    }
    return UINT16_MAX;
}

static uint16_t pocsag_next_channel(uint16_t channel) {
    for (uint16_t n = 0; n <= MR_CHANNEL_LAST; n++) {
        channel = (channel >= MR_CHANNEL_LAST) ? MR_CHANNEL_FIRST : (uint16_t)(channel + 1u);
        if (pocsag_channel_freq(channel)) return channel;
    }
    return UINT16_MAX;
}

static bool pocsag_alpha_frequency(uint32_t freq) {
    return freq >= POCSAG_ALPHA_FREQ_MIN && freq <= POCSAG_ALPHA_FREQ_MAX;
}

static uint16_t pocsag_channel_position(uint16_t channel) {
    uint16_t position = 0;
    for (uint16_t ch = MR_CHANNEL_FIRST; ch < channel; ch++) {
        if (pocsag_channel_freq(ch)) position++;
    }
    return position;
}

/* ============================================================
 * Décodage BCH & slicers communs
 * ============================================================ */
static unsigned ones(uint32_t v) {
    unsigned n = 0;
    for (; v; v &= v - 1u) n++;
    return n;
}

static uint32_t syndrome(uint32_t cw) {
    uint32_t r = cw >> 1;
    for (unsigned i = 30; i >= 10u; i--)
        if (r & (1u << i)) r ^= GEN << (i - 10u);
    return r;
}

#ifdef ENABLE_POCSAG_PA8
static unsigned fix(uint32_t *pcw) {
    uint32_t cw = *pcw, s = syndrome(cw);
    unsigned q = 1;
    if (s) {
        uint32_t t = 1;
        unsigned i = 1;
        while (t != s) {
            t <<= 1;
            if (t & 0x400u) t ^= GEN;
            if (++i > 31u) return 0;
        }
        cw ^= 1u << i;
        q = 2;
    }
    if (ones(cw) & 1u) {
        if (s) return 0;
        cw ^= 1u;
        q = 2;
    }
    *pcw = cw;
    return q;
}
#else
/* Le modem ne donne qu'une lecture : jusqu'à deux bits faux corrigés. */
static uint32_t syndrome_up(uint32_t t) {
    t <<= 1;
    return (t & 0x400u) ? t ^ GEN : t;
}

static unsigned fix(uint32_t *pcw) {
    const uint32_t cw = *pcw, s = syndrome(cw);
    const unsigned odd = ones(cw) & 1u;
    if (!s) {                                  /* au plus le bit de parité */
        *pcw = cw ^ odd;
        return 1u + odd;
    }
    uint32_t a = 1;
    for (unsigned i = 1; i <= 31u; i++, a = syndrome_up(a)) {
        if (a == s) {                          /* parité restée paire : elle est fausse aussi */
            *pcw = cw ^ (1u << i) ^ (odd ^ 1u);
            return 3u - odd;
        }
        if (odd) continue;
        uint32_t c = a;
        for (unsigned j = i + 1u; j <= 31u; j++) {
            c = syndrome_up(c);
            if ((a ^ c) == s) {
                *pcw = cw ^ (1u << i) ^ (1u << j);
                return 3;                      /* peut aussi être du bruit */
            }
        }
    }
    return 0;
}
#endif

static void addc(sl_t *m, unsigned ch) {
    if (m->len < MSG_MAX) m->text[m->len++] = (char)ch;
}
static void adda(sl_t *m, unsigned ch) {
    if (m->alen < MSG_MAX) m->atext[m->alen++] = (char)ch;
}

static void pocsag_reset_slicer_common(sl_t *m, uint8_t idx, uint8_t num, uint16_t baud) {
    pocsag_memset(m, 0, sizeof(*m));
    m->num  = num;
    m->word = HUNT;
    m->step = (baud == BAUD_512) ? STEP_512 : STEP_1200;
    m->dup  = (baud == BAUD_512) ? DUP_512  : DUP_1200;
    m->text  = s_slPool[idx];
    m->atext = s_slPool[NSL + idx];
}

/* ============================================================
 * Décodage — Mode Standard
 * ============================================================ */
static bool preferAlpha(const sl_t *m, unsigned nn) {
    if (m->func != FUNC_NUMERIC || m->alen < AUTO_MIN_ALPHA) return false;
    int score = -(int)m->actrl * 8, letters = 0;
    unsigned spaces = 0, words = 0, run = 0;
    for (unsigned i = 0; i < m->alen; i++) {
        unsigned ch = (uint8_t)m->atext[i];
        if (ch == GAP) continue;
        if ((ch | 32u) - 'a' < 26u) { score += 3; letters++; run++; continue; }
        if (run >= 2u) words++;
        run = 0;
        if (ch == ' ') { score++; spaces++; }
        else return false;
    }
    if (run >= 2u) words++;
    for (unsigned i = 0; i < nn; i++) {
        unsigned ch = (uint8_t)m->text[i];
        if (ch == GAP) continue;
        if (ch - '0' < 10u) score -= 2;
        else if (ch == ' ' || ch == '-') score--;
        else score += 4;
    }
    return (unsigned)letters >= AUTO_MIN_LETTERS && spaces >= 2u && words >= 3u &&
           (unsigned)letters * 3u >= m->alen * 2u && score >= AUTO_MARGIN;
}

static void storeNewPage(const sl_t *m, const uint8_t *t, unsigned n, uint8_t lost) {
    unsigned msg_len = (n == 0) ? 1u : n;   /* jamais 0 : page vide = corruption */
    uint16_t current_offset = pocsag_pool_alloc(msg_len, NULL);

    if (g.mikeMode && n == 0) {
        s_buf[0] = (char)(lost ? '?' : ' ');
        pocsag_pool_write(current_offset, s_buf, 1u);
    } else {
        for (unsigned i = 0; i < n; i++)
            s_buf[i] = ((uint8_t)t[i] == GAP) ? '?' : (char)t[i];
        pocsag_pool_write(current_offset, s_buf, n);
    }

    g_hdr.head = (uint16_t)((g_hdr.head + MAX_MSGS - 1u) % MAX_MSGS);
    if (g_hdr.count < MAX_MSGS) g_hdr.count++;

    page_t p;
    p.ric = m->ric;
    p.freq = g.current_freq;
    p.offset = current_offset;
    p.len = (uint16_t)msg_len;
    p.flags = 0;
    p._pad[0] = p._pad[1] = p._pad[2] = 0;
    page_set_func(&p, m->func);
    page_set_alpha(&p, m->alpha);
    page_set_baud(&p, (g.baud == BAUD_512) ? 1u : 0u);
    if (!g.mikeMode)
        page_set_long(&p, (n > PART_TEXT) ? 1u : 0u);
    pocsag_page_store_phys(g_hdr.head, &p);

    g.nOk++;
    g.cur = 0;
    g.top = 0;
    g_cur_valid = false;
    g.hasUnread = true;
}

static void mergeWithFlash(uint16_t old_off, unsigned old_len, unsigned new_len, unsigned out_len) {
    if (old_len > MSG_MAX) old_len = MSG_MAX;
    if (out_len > MSG_MAX) out_len = MSG_MAX;
    char chunk[32];
    unsigned pos = 0;
    while (pos < out_len && pos < old_len) {
        unsigned take = out_len - pos;
        if (take > old_len - pos) take = old_len - pos;
        if (take > sizeof(chunk)) take = sizeof(chunk);
        pocsag_pool_read((uint16_t)((old_off + pos) % POCSAG_POOL_SIZE), chunk, take);
        for (unsigned i = 0; i < take; i++) {
            unsigned idx = pos + i;
            if (chunk[i] != '?' && (uint8_t)chunk[i] != GAP) {
                if (g.mikeMode || idx >= new_len || s_buf[idx] == '?')
                    s_buf[idx] = chunk[i];
            }
        }
        pos += take;
    }
}

#ifndef ENABLE_POCSAG_PA8
/* Le même message répété ? Même longueur, et au plus un caractère connu sur dix différent.
 * Sinon deux messages au même RIC se mélangeaient en un seul. */
static bool same_message(const page_t *q, const uint8_t *t, unsigned n) {
    if (q->len != n) return false;
    unsigned both = 0, diff = 0;
    for (unsigned i = 0; i < n; i++) {
        char c;
        pocsag_pool_read((uint16_t)((q->offset + i) % POCSAG_POOL_SIZE), &c, 1u);
        if (c == '?' || t[i] == GAP) continue;
        both++;
        diff += c != (char)t[i];
    }
    return both && diff * 10u <= both;
}
#endif

static void closePage(sl_t *m) {
    if (!m->has) return;
    m->has = 0;
#ifndef ENABLE_POCSAG_PA8
    if (m->weak) return;                /* adresse douteuse jamais confirmée */
#endif

    if (g.mikeMode) {
        pocsag_memcpy(m->text, m->atext, m->alen);
        m->len   = m->alen;
        m->alpha = 1;
    } else {
        unsigned nn = m->len;
        while (nn > 0u && m->text[nn - 1u] == ' ') nn--;
        m->alpha = (uint8_t)preferAlpha(m, nn);
        if (m->alpha) {
            pocsag_memcpy(m->text, m->atext, m->alen);
            m->len = m->alen;
        }
    }

    const uint8_t *t = (const uint8_t *)m->text;
    unsigned n = m->len, gaps = 0;
    uint8_t lost = 0;
    while (n && (t[n - 1u] == GAP || (m->func == FUNC_NUMERIC && t[n - 1u] == ' '))) {
        lost |= (uint8_t)(t[--n] == GAP);
    }
    for (unsigned i = 0; i < n; i++) gaps += (t[i] == GAP);

    if (g.filterOn) {
        if (g.mikeMode) {
            if (!n || 2u * gaps > n || n < POCSAG_MIN_MSG_LEN) return;
            unsigned letters = 0;
            for (unsigned i = 0; i < n; i++) {
                unsigned ch = (uint8_t)t[i];
                if (ch == GAP) continue;
                if ((ch | 32u) - 'a' < 26u) letters++;
            }
            if (letters == 0u) return;
        } else {
            if (m->func == FUNC_NUMERIC && n > 0u && !m->alpha)
                return;
            if (n == 0u) return;
            if (n > 0u && n < POCSAG_MIN_MSG_LEN) return;
            if (2u * gaps > n) return;
            if (m->nBad + m->nFixed > 16u && m->nFixed * 2u > m->nBad + m->nFixed)
                return;
            unsigned alnum = 0;
            for (unsigned i = 0; i < n; i++) {
                unsigned ch = (uint8_t)t[i];
                if (ch == GAP) continue;
                if (pocsag_is_alnum((unsigned char)ch)) alnum++;
            }
            if (n > 0u && alnum == 0u) return;
        }
    }

    if (!g.mikeMode) {
        uint32_t h = pocsag_page_hash(m->ric, m->func, m->text, n);
        if (pocsag_page_repeat(h)) return;
    }

    g.redraw |= REDRAW_FRAME;

    unsigned maxMergeScan = g.mikeMode ? 2u : 8u;
    for (unsigned j = 0; j < g_hdr.count && j < maxMergeScan; j++) {
        page_t q;
        pocsag_page_load(j, &q);
        if (q.ric != m->ric || PAGE_GET_FUNC(&q) != m->func) continue;
#ifndef ENABLE_POCSAG_PA8
        if (!same_message(&q, t, n)) continue;
#endif

        if (g.mikeMode) {
            for (unsigned i = 0; i < n; i++)
                s_buf[i] = ((uint8_t)t[i] == GAP) ? '?' : (char)t[i];

            if (PAGE_GET_ALPHA(&q) != m->alpha) {
                if (!m->alpha) return;
                page_set_alpha(&q, 1);
                if (n > q.len) q.offset = pocsag_pool_alloc(n, &j);
                q.len = (uint16_t)n;
                pocsag_pool_write(q.offset, s_buf, n);
                pocsag_page_store_phys(pocsag_phys(j), &q);
                if (j == 0) g_cur_valid = false;
                return;
            }

            mergeWithFlash(q.offset, q.len, n, n);
            if (n > q.len) q.offset = pocsag_pool_alloc(n, &j);
            pocsag_pool_write(q.offset, s_buf, n);
            if (n > q.len) q.len = (uint16_t)n;
            pocsag_page_store_phys(pocsag_phys(j), &q);
            if (j == 0) g_cur_valid = false;
            return;
        } else {
            unsigned out_len = (q.len > n) ? q.len : n;
            if (out_len > MSG_MAX) out_len = MSG_MAX;

            for (unsigned i = 0; i < out_len; i++)
                s_buf[i] = (i < n && (uint8_t)t[i] != GAP) ? (char)t[i] : '?';

            mergeWithFlash(q.offset, q.len, n, out_len);

            if (PAGE_GET_ALPHA(&q) != m->alpha && !m->alpha) return;
            if (m->alpha) page_set_alpha(&q, 1);

            if (out_len > q.len) q.offset = pocsag_pool_alloc(out_len, &j);
            pocsag_pool_write(q.offset, s_buf, out_len);
            q.len = (uint16_t)out_len;
            page_set_long(&q, (out_len > PART_TEXT) ? 1u : 0u);
            pocsag_page_store_phys(pocsag_phys(j), &q);
            if (j == 0) g_cur_valid = false;
            return;
        }
    }

    storeNewPage(m, t, n, lost);
}

static void codeword(sl_t *m, uint32_t cw) {
    unsigned good = fix(&cw);

#ifndef ENABLE_POCSAG_PA8
    /* Un mot du bruit paraît corrigeable à deux bits une fois sur quatre, et la moitié
     * ressemble à une adresse. Avec deux bits faux, une adresse ne coupe donc pas la page
     * ouverte (mot perdu), et n'en ouvre une que si un mot de texte sûr la suit. */
    if (m->weak) {
        if (good && good < 3u && cw >> 31) m->weak = 0;
        else closePage(m);
    }
    if (good == 3u && !(cw >> 31) && cw != IDLE && m->has) good = 0;
#endif

    if (g.mikeMode) {
        bool decodeAlpha = true;

        if (!good || cw + 1u < 2u) {
            if (!m->has) return;
            if (++m->badrun >= BAD_RUN) { closePage(m); return; }

            unsigned left = m->ana + 20u;
            for (; left >= 7u; left -= 7u) adda(m, GAP);
            m->ana = (uint8_t)left;
            m->aacc = 0;
            m->ataint = left != 0u;
            return;
        }

        m->ok++;
        m->live = 1;
        if (cw == IDLE) { closePage(m); return; }
        if (cw >> 31) {
            if (!m->has) return;
            m->badrun = 0;
            if (decodeAlpha) {
                for (unsigned i = 30; i > 10u; i--) {
                    unsigned bit = (cw >> i) & 1u;
                    m->aacc |= (uint8_t)(bit << m->ana);
                    if (++m->ana == 7u) {
                        unsigned ch = m->aacc;
                        if (m->ataint) adda(m, GAP);
                        else if (ch < 128u) adda(m, ALPHA[ch]);
                        m->ataint = 0;
                        m->aacc = m->ana = 0;
                    }
                }
            }
            return;
        }

        closePage(m);
        m->ric = (((cw >> 13) & 0x3FFFFu) << 3) | (m->word >> 1);
        m->func = (uint8_t)((cw >> 11) & 3u);
        m->at = g.n;
#ifndef ENABLE_POCSAG_PA8
        m->weak = good == 3u;
#endif
        m->has = 1;
        m->acc = m->na = m->len = m->taint = m->badrun = m->alpha = 0;
        m->alen = m->aacc = m->ana = m->ataint = m->actrl = 0;
        pocsag_memset(m->text, 0, MSG_MAX);
        pocsag_memset(m->atext, 0, MSG_MAX);
        m->nFixed = m->nBad = 0;
        return;
    }

    /* Mode standard */
    unsigned n = (m->func == FUNC_NUMERIC) ? 4u : 7u;
    if (!good || cw + 1u < 2u) {
        m->nBad++;
        if (!m->has) return;
        if (++m->badrun >= BAD_RUN) { closePage(m); return; }
        unsigned left = m->na + 20u;
        for (; left >= n; left -= n) addc(m, GAP);
        m->na = (uint8_t)left;
        m->acc = 0;
        m->taint = left != 0u;
        if (m->func == FUNC_NUMERIC) {
            left = m->ana + 20u;
            for (; left >= 7u; left -= 7u) adda(m, GAP);
            m->ana = (uint8_t)left;
            m->aacc = 0;
            m->ataint = left != 0u;
        }
        return;
    }
    if (good >= 2u) m->nFixed++;
    m->ok++;
    m->live = 1;
    if (cw == IDLE) { closePage(m); return; }
    if (cw >> 31) {
        if (!m->has) return;
        m->badrun = 0;
        for (unsigned i = 30; i > 10u; i--) {
            unsigned bit = (cw >> i) & 1u;
            if (m->na < 8u) m->acc |= (uint8_t)(bit << m->na);
            if (++m->na == n) {
                unsigned ch = m->acc;
                if (n == 4u) ch = (uint8_t)NUMERIC[ch];
                if (m->taint) addc(m, GAP);
                else if (ch - 32u < 95u) addc(m, ch);
                m->taint = 0;
                m->acc = m->na = 0;
            }
            if (m->func == FUNC_NUMERIC) {
                if (m->ana < 8u) m->aacc |= (uint8_t)(bit << m->ana);
                if (++m->ana == 7u) {
                    unsigned ch = m->aacc;
                    if (m->ataint) adda(m, GAP);
                    else if (ch - 32u < 95u) adda(m, ch);
                    else if (m->actrl < 255u) m->actrl++;
                    m->ataint = 0;
                    m->aacc = m->ana = 0;
                }
            }
        }
        return;
    }
    closePage(m);
    m->ric = (((cw >> 13) & 0x3FFFFu) << 3) | (m->word >> 1);
    m->func = (uint8_t)((cw >> 11) & 3u);
    m->at = g.n;
#ifndef ENABLE_POCSAG_PA8
    m->weak = good == 3u;
#endif
    m->has = 1;
    m->acc = m->na = m->len = m->taint = m->badrun = m->alpha = 0;
    m->alen = m->aacc = m->ana = m->ataint = m->actrl = 0;
    m->nFixed = m->nBad = 0;
}

#ifdef ENABLE_POCSAG_PA8
__attribute__((noinline))
static void seqBit(sl_t *m, uint32_t b) {
    uint32_t sr = (m->sr << 1) | b;
    m->sr = sr;
    if (m->word == HUNT) {
        unsigned e = ones(sr ^ SYNC);
        if (e <= SYNC_ERR || e >= 32u - SYNC_ERR) {
            m->inv = e > 16u ? 0xFFFFFFFFu : 0u;
            m->word = 0;
            m->nb = 0;
            if (!g.baud && g.candidateBaud) g.baud = g.candidateBaud;
            g.nSync++;
        }
        return;
    }
    if (++m->nb < 32u) return;
    m->nb = 0;
    uint32_t cw = sr ^ m->inv;
    if (m->word == BATCH_WORDS) {
        if (ones(cw ^ SYNC) <= SYNC_ERR || (m->excuse && m->live)) m->word = 0;
        else { closePage(m); m->word = HUNT; }
        m->excuse = m->live = 0;
        return;
    }
    codeword(m, cw);
    m->word++;
}

static void slice(sl_t *m, int32_t y) {
    int32_t a = y < 0 ? -y : y;
    if (a > m->amp) m->amp += (a - m->amp) >> 2;
    else m->amp -= m->amp >> 10;
    int32_t t = (m->amp * m->num) >> 3;
    int32_t r = m->rprev;
    if (y > t) r = 1;
    else if (y < -t) r = -1;
    m->phase += m->step;
    if ((r > 0) != (m->rprev > 0))
        m->phase += (32768 + (m->step >> 1) - m->phase) >> PLL_SHIFT;
    m->rprev = r;
    if (m->phase >= 65536) {
        m->phase -= 65536;
        seqBit(m, r <= 0);
    }
}
#endif

/* ============================================================
 * Affichage & LED
 * ============================================================ */
static void pocsag_audio_update(void) {
    const bool active = g.audioOn && g.rxLocked;
    if (g.audioActive == active) return;
    g.audioActive = active;
    if (active) AUDIO_AudioPathOn();
    else AUDIO_AudioPathOff();
}

static void ledTick(void) {
    const uint32_t now = pocsag_ticks_ms();

    if (g.rxLocked) {
        if (!g.rxLed) {
            g.led = 1;
            g.rxLed = true;
            BK4819_ToggleGpioOut(BK4819_GPIO6_PIN2_GREEN, true);
            BK4819_ToggleGpioOut(BK4819_GPIO5_PIN1_RED, true);
        }
        return;
    }
    if (g.rxLed) {
        g.rxLed = false;
        g.led = 0;
        g.ledNextMs = now;
        BK4819_ToggleGpioOut(BK4819_GPIO6_PIN2_GREEN, false);
        BK4819_ToggleGpioOut(BK4819_GPIO5_PIN1_RED, false);
    }
    if ((int32_t)(now - g.ledNextMs) < 0) return;

    if (g.led) {
        g.led = 0;
        BK4819_ToggleGpioOut(BK4819_GPIO6_PIN2_GREEN, false);
        BK4819_ToggleGpioOut(BK4819_GPIO5_PIN1_RED, false);
        const uint32_t period = g.hasUnread ? LED_PERIOD_UNREAD_MS : LED_PERIOD_SCAN_MS;
        const uint32_t on     = g.hasUnread ? LED_ON_UNREAD_MS     : LED_ON_SCAN_MS;
        g.ledNextMs = now + (period - on);
    } else {
        g.led = 1;
        if (g.hasUnread) BK4819_ToggleGpioOut(BK4819_GPIO5_PIN1_RED, true);
        else BK4819_ToggleGpioOut(BK4819_GPIO6_PIN2_GREEN, true);
        g.ledNextMs = now + (g.hasUnread ? LED_ON_UNREAD_MS : LED_ON_SCAN_MS);
    }
}

static void pocsag_channel_label(uint16_t ch, char *dst, size_t maxLen) {
    if (!maxLen) return;
    dst[0] = '\0';
    uint32_t freq = pocsag_channel_freq(ch);
    if (!freq) return;
    if (g.showNames) {
        char name[12];
        SETTINGS_FetchChannelName(name, ch);
        name[10] = '\0';
        if (name[0]) {
            snprintf(dst, maxLen, "%s", name);
            return;
        }
    }
    snprintf(dst, maxLen, "%u.%05u", (unsigned)(freq / 100000u), (unsigned)(freq % 100000u));
    RemoveTrailZeros(dst);
}

static void pocsag_get_channel_label_for_freq(uint32_t freq, char *dst1, size_t maxLen) {
    if (!maxLen) return;
    dst1[0] = '\0';
    for (uint16_t ch = MR_CHANNEL_FIRST; ch <= MR_CHANNEL_LAST; ch++) {
        if (pocsag_channel_freq(ch) == freq) {
            pocsag_channel_label(ch, dst1, maxLen);
            return;
        }
    }
}

__attribute__((noinline))
static void draw(void)
{
    char s1[6]  __attribute__((aligned(4)));
    char s2[64] __attribute__((aligned(4)));
    unsigned lim = 0;

    UI_DisplayClear();
    UI_StatusClear();

    pocsag_cur_load();
    const page_t *p = &g_cur_page;

    /* ---- Barre de statut (en haut) ---- */
    if (g_hdr.count && !g.showScan) {
        char freqStr[24];
        char fBuf[16];
        if (pocsag_freq_valid(p->freq))
            printFreq(fBuf, p->freq);
        else
            strcpy(fBuf, "---.-----");
        snprintf(freqStr, sizeof(freqStr), "%s", fBuf);
        UI_PrintStringSmallBold(freqStr, 0, 0, 0xFF);
    }

    if (g.mikeMode) {
        UI_PrintStringSmallBold("A", 64, 0, 0xFF);
    }

    if (g.audioOn) {
        UI_PrintStringSmallBold("S", 80, 0, 0xFF);
    }

    if (g.refresh == 0 || !g.battOk) {
        BOARD_ADC_GetBatteryInfo(&gBatteryCurrentVoltage);
        BOARD_ADC_GetBatteryInfo(&gBatteryVoltages[gBatteryCheckCounter++ % 4]);
        BATTERY_GetReadings();
        g.battOk = 1;
    }
    sprintf(s1, "%u%%", (unsigned)BATTERY_VoltsToPercent(gBatteryVoltageAverage));
    UI_PrintStringSmallBoldRight(s1, 127, 0xFF);

    /* ---- Corps : page courante ou mode scan ---- */
    if (!g.showScan && g_hdr.count) {
        char lab[16];
        lab[0] = '\0';
        if (g.cw) {
            snprintf(lab, sizeof(lab), "%lu", (unsigned long)p->ric);
        } else {
            pocsag_get_channel_label_for_freq(p->freq, lab, sizeof(lab));
        }
        UI_PrintStringSmallBold(lab, 0, 0, 0);

        char fx[4];
        snprintf(fx, sizeof(fx), "F%u", PAGE_GET_FUNC(p));
        unsigned capsEnd = CAPS_END;
        char *o = s2 + sprintf(s2, "%u/%u %s", g.cur + 1u, g_hdr.count, fx);
        capsEnd -= 4u * (unsigned)(o - s2);
        GUI_DisplaySmallestDark(s2, (uint8_t)capsEnd, 0, false, true);

        const unsigned w       = g.cw ? (ROW_CHARS + CW_COMPACT) : ROW_CHARS;
        const unsigned maxRows = g.cw ? 8u : ROWS;
        const unsigned y0      = g.cw ? 8u : 0u;
        unsigned rows = 0;

        for (unsigned i = 0; i < p->len; i += w, rows++) {
            unsigned n = p->len - i;
            unsigned r = rows - g.top;
            if (n > w) n = w;

            pocsag_pool_read((uint16_t)((p->offset + i) % POCSAG_POOL_SIZE), s2, n);

            for (unsigned j = 0; j < n; j++)
                if ((uint8_t)s2[j] == GAP) s2[j] = '?';

            if (!g.mikeMode && r == maxRows - 1u && (i + n < p->len)) {
                if (n + 1u < sizeof(s2)) {
                    if (n >= w && n > 0u) s2[n - 1u] = '>';
                    else s2[n++] = '>';
                }
            }
            s2[n] = '\0';
            if (r >= maxRows) continue;

            if (g.cw) {
                GUI_DisplaySmallest(s2, 0, (uint8_t)(y0 + r * 6u), false, true);
            } else {
                UI_PrintStringSmallBold(s2, 0, 0, (uint8_t)(1u + r));
            }
        }

        if (!g.cw && rows > ROWS)
            lim = rows - ROWS;
    } else if (g.showScan) {
        sprintf(s2, "%uCH %s", g.nCh, g.filterOn ? "F" : "R");
        UI_PrintStringSmallBold(s2, 0, 0, 0xFF);

        static const uint8_t colX[2] = { 0u, 127u };
        const uint16_t maxCells = 14u;
        uint16_t startIdx = 0;
        const uint16_t curPos = pocsag_channel_position(g.current_channel);
        if (g.nCh > maxCells) {
            if (curPos >= maxCells / 2u) {
                startIdx = (uint16_t)(curPos - maxCells / 2u);
                if (startIdx + maxCells > g.nCh)
                    startIdx = (uint16_t)(g.nCh - maxCells);
            }
        }

        char label[16];
        uint16_t displayed = 0;
        for (uint16_t k = startIdx; k < g.nCh && displayed < maxCells; k++) {
            uint16_t ch = pocsag_channel_at(k);
            if (ch == UINT16_MAX) break;
            pocsag_channel_label(ch, label, sizeof(label));

            uint8_t col = (uint8_t)(displayed / 7u);
            uint8_t row = (uint8_t)(displayed % 7u);
            if (col == 0)
                UI_PrintStringSmallBold(label, colX[0], 0, row);
            else
                UI_PrintStringSmallBoldRight(label, 125, row);
            displayed++;
        }
    } else {
        g.showScan = true;
        g.redraw |= REDRAW_ON;
    }

    g.lim = (uint8_t)lim;
}

/* ============================================================
 * Clavier & house-keeping
 * ============================================================ */
static void handleKeys(void)
{
    const uint32_t now = pocsag_ticks_ms();
    KEY_Code_t key = KEYBOARD_Poll();
    const uint8_t debounceMax = g.mikeMode ? 100u : KEY_DEBOUNCE_MAX_MS;

    if (key == KEY_INVALID) {
        if (g.keyDown) {
            if (!g.invalidAt) {
                g.invalidAt = now ? now : 1u;
            } else if ((uint32_t)(now - g.invalidAt) >= debounceMax) {
                g.keyDown   = false;
                g.repKey    = 0;
                g.invalidAt = 0;
                g.prevKey   = KEY_INVALID;
            }
        } else {
            g.prevKey = KEY_INVALID;
        }
        return;
    }
    g.invalidAt = 0;

    const bool newPress = !g.keyDown || (key != g.prevKey);
    if (newPress) {
        g.prevKey = key;
        g.repKey  = key;
        g.keyDown = true;
        g.repNext = now + KEY_REPEAT_DELAY_MS;
    }

    bool fire = newPress;
    if (!fire && key == g.repKey && (key == KEY_UP || key == KEY_DOWN)) {
        if ((int32_t)(now - g.repNext) >= 0) {
            g.repNext = now + KEY_REPEAT_PERIOD_MS;
            fire = true;
        }
    }
    if (!fire) return;

    BACKLIGHT_TurnOn();
    g.redraw |= REDRAW_ON;

    int d = (key == KEY_DOWN) - (key == KEY_UP);

    if (key == KEY_EXIT) {
        if (!g.showScan) {
            g.showScan = true;
            g.redraw |= REDRAW_ON;
            g.hasUnread = false;
        } else {
            g_pocsagScanStop = true;
        }
        return;
    }

    if (d) {
        if (g.showScan) {
            if (g_hdr.count) {
                g.showScan = false;
                g.hasUnread = false;
                g.redraw |= REDRAW_ON;
            }
        } else {
            if (!g_hdr.count) return;
            g.hasUnread = false;
            int stepTop = g.mikeMode ? d : (d * 4);
            int nextTop = (int)g.top + stepTop;
            if (nextTop < 0) nextTop = 0;
            if (nextTop > (int)g.lim) nextTop = (int)g.lim;
            if (nextTop != (int)g.top) {
                g.top = (uint8_t)nextTop;
            } else {
                int count = (int)g_hdr.count;
                int nc = ((int)g.cur + d) % count;
                if (nc < 0) nc += count;
                g.cur = (uint16_t)nc;
                g.top = 0;
                g_cur_valid = false;
            }
        }
        return;
    }

    if (key == KEY_2) {
        g.cur = 0; g.nOk = 0; g.top = 0;
        g.nSync = 0; g.nHits = 0; g.nWords = 0;
        for (unsigned rate = 0; rate < POCSAG_RATE_COUNT; rate++)
            for (unsigned k = 0; k < NSL; k++) g_sl[rate][k].ok = 0;
        g.hasUnread = false;
        pocsag_ram_wipe();
        g.showScan = true;
        g.redraw |= REDRAW_ON;
        return;
    }

    if (key == KEY_STAR) {
        if (g.showScan) {
            g.showNames ^= 1u;
        } else {
            g.cw ^= 1u;
            g.top = 0;
            g_cur_valid = false;
        }
        g.redraw |= REDRAW_ON;
        return;
    }

    if (key == KEY_1) {
        g.audioOn ^= 1u;
        pocsag_audio_update();
        g.redraw |= REDRAW_ON;
        return;
    }

    if (key == KEY_4) {
        g.filterOn ^= 1u;
        g.redraw |= REDRAW_ON;
        return;
    }

    if (key == KEY_6 && pocsag_alpha_frequency(g.current_freq)) {
        g.alphaEnabled = !g.alphaEnabled;
        g.mikeMode = g.alphaEnabled;
        g.restartListen = true;
        g.redraw |= REDRAW_ON;
        return;
    }
}

static void backlightTick(void) {
    if (gNextTimeslice_500ms) {
        gNextTimeslice_500ms = false;
        if (gBacklightCountdown > 0 && --gBacklightCountdown == 0 &&
            gEeprom.BACKLIGHT_TIME < 7u) {
            BACKLIGHT_TurnOff();
        }
    }
}

static void houseSlow(void) {
    ledTick();
    backlightTick();
    handleKeys();
}

static void house(void) {
    ledTick();
    if (g.inListen) return;
    handleKeys();
    if (g_pocsagScanStop) return;
    if (g.redraw & REDRAW_FRAME) BACKLIGHT_TurnOn();
    backlightTick();
    if (++g.refresh >= REFRESH_SLOTS) g.redraw |= REDRAW_ON;
    if (!g.redraw) return;
    g.redraw = 0;
    g.refresh = 0;
    draw();
    ST7565_BlitStatusLine();
    ST7565_BlitFullScreen();
}

static void pocsag_settle(void) {
#ifndef ENABLE_POCSAG_PA8
    SYSTEM_DelayMs(MODEM_SETTLE_MS);            /* le RSSI seul est à stabiliser */
    return;
#endif
    if (g.mikeMode) {
        SYSTEM_DelayMs(POCSAG_SETTLE_MS);
        return;
    }
    const uint32_t t0 = pocsag_ticks_ms();
    /* Attente passive : le CPU est libre, mais on ne poll pas le clavier
     * 12 fois par canal. Un seul passage à mi-chemin suffit. */
    while ((uint32_t)(pocsag_ticks_ms() - t0) < POCSAG_SETTLE_MS) {
        if (g_pocsagScanStop) return;
        if ((uint32_t)(pocsag_ticks_ms() - t0) >= (POCSAG_SETTLE_MS / 2u)) {
            handleKeys();
            break;
        }
    }
    /* attendre la fin du settle sans poll */
    while ((uint32_t)(pocsag_ticks_ms() - t0) < POCSAG_SETTLE_MS) {
        if (g_pocsagScanStop) return;
    }
}

#ifdef ENABLE_POCSAG_PA8
static void pocsag_rate_score(uint16_t baud, unsigned run,
                              uint16_t *good, uint16_t *bad, uint16_t *q) {
    if (baud == BAUD_1200) {
        const unsigned m = run & 7u;
        const unsigned err = (m <= 4u) ? m : (8u - m);
        if (run >= 6u && run <= 44u && err <= 1u) (*good)++;
        else (*bad)++;
        if (run >= 3u && run <= 44u && (m == 3u || m == 4u || m == 5u)) (*q)++;
    } else {
        const unsigned spb = 19u;
        const unsigned rem = run % spb;
        const unsigned err = (rem <= spb / 2u) ? rem : (spb - rem);
        if (run >= 14u && run <= 95u && err <= 2u) (*good)++;
        else (*bad)++;
        if (run >= 9u && run <= 95u && err <= 5u) (*q)++;
    }
}

/* Les deux cadences sont testées en parallèle; la synchronisation choisit le décodeur. */
static bool listen(uint32_t dwell_ms) {
    static const uint16_t bauds[POCSAG_RATE_COUNT] = { BAUD_512, BAUD_1200 };
    sl_t *sl = NULL;
    int32_t box4[4] = {0, 0, 0, 0}, sum4 = 0, dc = (int32_t)(BIAS_CODE << 4);
    uint16_t good[POCSAG_RATE_COUNT] = {0, 0};
    uint16_t bad[POCSAG_RATE_COUNT] = {0, 0};
    uint16_t q[POCSAG_RATE_COUNT] = {0, 0};
    uint8_t run[POCSAG_RATE_COUNT] = {0, 0};
    unsigned bi = 0;

    g.baud = 0;
    g.restartListen = false;
    for (unsigned rate = 0; rate < POCSAG_RATE_COUNT; rate++) {
        for (unsigned k = 0; k < NSL; k++)
            pocsag_reset_slicer_common(&g_sl[rate][k], (uint8_t)k,
                                       (uint8_t)(2u + (k % NSL)), bauds[rate]);
    }

    const uint32_t start = g.n;
    const uint16_t sync0 = g.nSync;
    uint32_t lastBatch = 0;
    bool active = false;
    uint32_t next = pocsag_cycles_48mhz();
    uint16_t cnt = 0;

    g.busyFor = 0;
    g.rxLocked = false;
    g.inListen = true;
    pocsag_audio_update();

    while (!g_pocsagScanStop) {
        while ((int32_t)(pocsag_cycles_48mhz() - next) < 0) {
            if (g_pocsagScanStop) break;
        }
        if (g_pocsagScanStop) break;
        next += CYC_PER_SAMPLE;
        g.n++;

        int32_t adc = pocsag_af_capture_sample();
        dc += ((adc << 4) - dc) >> 7;
        int32_t x = adc - (dc >> 4);
        sum4 += x - box4[bi & 3u];
        box4[bi & 3u] = x;
        bi = (bi + 1u) & 3u;

        if (!g.baud) {
            for (unsigned rate = 0; rate < POCSAG_RATE_COUNT; rate++) {
                sl_t *candidate = g_sl[rate];
                g.candidateBaud = bauds[rate];
                g.sl = candidate;
                int32_t before = candidate[0].rprev;
                for (unsigned k = 0; k < NSL; k++) slice(&candidate[k], sum4);

                if (run[rate] < 255u) run[rate]++;
                if (candidate[0].rprev != before) {
                    pocsag_rate_score(bauds[rate], run[rate],
                                      &good[rate], &bad[rate], &q[rate]);
                    run[rate] = 0;
                }

                if (g.baud ||
                    (good[rate] >= POCSAG_LOCK_GOOD &&
                     bad[rate] * POCSAG_LOCK_RATIO <= good[rate])) {
                    g.baud = bauds[rate];
                    break;
                }
            }
        } else {
            const unsigned rate = (g.baud == BAUD_512) ? 0u : 1u;
            sl = g_sl[rate];
            g.sl = sl;
            g.candidateBaud = g.baud;
            int32_t before = sl[0].rprev;
            for (unsigned k = 0; k < NSL; k++) slice(&sl[k], sum4);
            if (run[rate] < 255u) run[rate]++;
            if (sl[0].rprev != before) {
                pocsag_rate_score(g.baud, run[rate],
                                  &good[rate], &bad[rate], &q[rate]);
                run[rate] = 0;
            }
        }

        if (g.baud) {
            const unsigned rate = (g.baud == BAUD_512) ? 0u : 1u;
            sl = g_sl[rate];
            g.sl = sl;
        }

        if (++cnt >= HOUSE_EVERY) {
            cnt = 0;
            houseSlow();
            if (g_pocsagScanStop || g.restartListen) break;
            if (g.mikeMode && g.baud) {
                while ((int32_t)(pocsag_cycles_48mhz() - next) >= 0) {
                    next += CYC_PER_SAMPLE;
                    g.n++;
                    for (unsigned k = 0; k < NSL; k++) {
                        if (sl[k].word == BATCH_WORDS) sl[k].excuse = 1;
                        sl[k].phase += sl[k].step;
                        if (sl[k].phase >= 65536) {
                            sl[k].phase -= 65536;
                            seqBit(&sl[k], 0);
                        }
                    }
                }
            }
        }

        bool inBatch = false;
        if (sl) {
            for (unsigned k = 0; k < NSL; k++)
                if (sl[k].word != HUNT) inBatch = true;
        }
        if (inBatch) lastBatch = g.n;

        const uint32_t elapsed = g.n - start;
        if (!active) {
            const unsigned rate = (g.baud == BAUD_512) ? 0u : 1u;
            if (g.nSync != sync0 ||
                (g.baud && good[rate] >= POCSAG_LOCK_GOOD &&
                 bad[rate] * POCSAG_LOCK_RATIO <= good[rate])) {
                active = true;
                g.rxLocked = true;
                pocsag_audio_update();
                g.nHits++;
                lastBatch = g.n;
            } else if (elapsed >= MS_SAMPLES(dwell_ms)) {
                g.lastGood = good[0] > good[1] ? good[0] : good[1];
                const unsigned statsRate = (good[0] >= good[1]) ? 0u : 1u;
                g.lastBad = bad[statsRate];
                g.lastQ = q[statsRate];
                g.rxLocked = false;
                pocsag_audio_update();
                g.inListen = false;
                return g.restartListen;
            }
            continue;
        }
        if (g.nSync == sync0) {
            if (elapsed >= MS_SAMPLES(POCSAG_SYNC_WAIT_MS)) break;
        } else if (!inBatch && g.n - lastBatch >= MS_SAMPLES(POCSAG_END_MS)) {
            break;
        }
        if (elapsed >= MS_SAMPLES(POCSAG_MAX_RX_MS)) break;
    }

    g.rxLocked = false;
    pocsag_audio_update();
    if (!g.restartListen && sl) {
        for (unsigned k = 0; k < NSL; k++) {
            closePage(&sl[k]);
            g.nWords += sl[k].ok;
        }
    }
    g.inListen = false;
    return g.restartListen;
}
#else
/* ============================================================
 * Réception par le modem FSK du BK4819 (aucune modification matérielle)
 *
 * Le modem cherche lui-même le mot de synchro POCSAG et rend les bits par sa
 * FIFO, sur le bus déjà câblé. Réglages et cadence : pager de Falcon (BK4829),
 * validés sur K1; les registres FSK sont les mêmes sur le BK4819. REG_28, lui,
 * n'a pas le même sens et reste tel quel.
 * ============================================================ */
extern uint16_t regs_cache[128];        /* driver/bk4819.c : une valeur déjà écrite n'est pas réécrite */

#define MODEM_INT       0x2002u         /* REG_3F/REG_02 : fin de trame, synchro */
#define MODEM_INT_SYNC  0x0002u
#define MODEM_INT_DONE  0x2000u
#define MODEM_CTRL      0x00F8u         /* REG_59 : préambule de 16 octets, synchro de 4 */
#define MODEM_CLEAR     0x4000u
#define MODEM_RX        0x1000u
#define MODEM_1200      0x3065u         /* REG_72 : débit x 10,32444 */
#define MODEM_512       0x14A6u
/* Une trame : 30 lots moins leur dernier mot de code (2032 octets). Le modem a ainsi
 * le temps d'être réarmé avant la synchro du lot suivant, sinon ce lot est perdu. */
#define MODEM_WORDS     1016u
#define MODEM_LOST      0xA5C31E96u     /* à la place de ce mot : illisible, marqué '?' */
#define MODEM_READ_MAX  8u
#define MODEM_SYNC_ERR  4u              /* synchro entre deux lots plus fausse : émission finie */

/* en ticks de 10 ms */
#define TRY_1200        55u             /* sans synchro à 1200 : essai à 512 */
#define TRY_512         85u             /* le préambule (1125 ms) a déjà commencé depuis TRY_1200 */
#define TRY_512_FIRST   130u            /* canal déjà entendu à 512 : préambule entier et synchro */
#define END_1200        60u
#define END_512         140u
#define NEXT_1200       15u             /* synchro juste après une trame : la même page continue */
#define NEXT_512        25u
#define LOST_TICKS      30u             /* plus de porteuse depuis 300 ms */
#define MAX_TICKS       6000u
#define DUD_TICKS       1000u           /* porteuse sans POCSAG : pas réessayée avant 10 s */

/* Porteuse : RSSI au-dessus du bruit propre à chaque canal */
#define CARRIER_MARGIN  4u
#define CARRIER_LOOKS   3u
#define NOISE_CAP       4u
#define LEARN           4u
#define CH_LOOKS        0x0Fu
#define CH_DUD          0x40u
#define CH_SLOW         0x80u           /* dernier message reçu à 512 */
static uint16_t g_floor[MR_CHANNEL_LAST + 1] POCSAG_RAM;    /* bruit moyen x 16 */
static uint8_t  g_chan[MR_CHANNEL_LAST + 1] POCSAG_RAM;
static uint32_t g_dudAt POCSAG_RAM;

static const uint8_t MODEM_REGS[] = { 0x3F, 0x31, 0x58, 0x59, 0x5A, 0x5B, 0x5C, 0x5D, 0x5E, 0x70, 0x72 };
static uint16_t g_modemSaved[sizeof(MODEM_REGS)] POCSAG_RAM;

static struct {
    uint32_t batch[BATCH_WORDS];
    uint32_t atSync, last;
    uint16_t left, read;
    uint16_t hi;
    uint8_t  n, half, syncLeft, over, first;
    uint8_t  neg;                       /* lot suivant : 0 sens inconnu, 1 normal, 2 inversé */
    uint8_t  armed;                     /* FIFO réarmée pour la prochaine synchro */
} md POCSAG_RAM;

static void modem_write(uint8_t reg, uint16_t v) {
    BK4819_WriteRegister((BK4819_REGISTER_t)reg, v);
}

static void modem_open(void) {
    for (unsigned i = 0; i < sizeof(MODEM_REGS); i++)
        g_modemSaved[i] = BK4819_ReadRegister((BK4819_REGISTER_t)MODEM_REGS[i]);
    modem_write(0x31, g_modemSaved[1] & (uint16_t)~0x000Au);    /* ni brouilleur ni compresseur */
    modem_write(0x3F, MODEM_INT);
}

static void modem_close(void) {
    for (unsigned i = 0; i < sizeof(MODEM_REGS); i++)
        modem_write(MODEM_REGS[i], g_modemSaved[i]);
}

static void modem_listen(void) {
    modem_write(0x59, MODEM_CTRL | MODEM_CLEAR | MODEM_RX);
    modem_write(0x59, MODEM_CTRL | MODEM_RX);
}

static void modem_off(void) {
    modem_write(0x59, MODEM_CTRL);
    modem_write(0x70, 0);
    modem_write(0x58, 0);
}

/* Drapeaux du modem. La remise à zéro ne doit pas être sautée par le cache. */
static uint16_t modem_flags(void) {
    uint16_t flags = 0;
    for (unsigned i = 0; i < 4u && (BK4819_ReadRegister((BK4819_REGISTER_t)0x0C) & 1u); i++) {
        regs_cache[0x02] = 0xFFFFu;
        modem_write(0x02, 0);
        flags |= BK4819_ReadRegister((BK4819_REGISTER_t)0x02);
    }
    return flags;
}

static void modem_arm(uint16_t baud) {
    g.baud = baud;
    modem_off();
    modem_write(0x58, 0x00C1u);         /* FSK 1.2K, gain 0, en marche */
    modem_write(0x70, 0x00ACu);
    modem_write(0x72, baud == BAUD_512 ? MODEM_512 : MODEM_1200);
    modem_write(0x5A, (uint16_t)(SYNC >> 16));
    modem_write(0x5B, (uint16_t)SYNC);
    modem_write(0x5C, 0x5625u);         /* sans CRC */
    modem_write(0x5D, 0xEFE0u);         /* 2032 octets */
    (void)modem_flags();
    modem_listen();
    md.left = 0;
    md.neg = 0;
    md.half = 0;
    md.syncLeft = 0;
    md.over = 0;
    md.n = 0;
    md.first = 0;
    md.armed = 0;
}

/* Un lot complet, remis à l'endroit : d'après sa synchro, sinon ses mots de
 * repos, sinon son premier mot lisible, qui ne peut pas être un message. */
static void modem_flush(sl_t *m) {
    unsigned neg = md.neg;
    if (!neg) {
        unsigned plain = 0, inv = 0;
        for (unsigned i = 0; i < md.n; i++) {
            const unsigned e = ones(md.batch[i] ^ IDLE);
            plain += e <= 2u;
            inv += e >= 30u;
        }
        /* Si aucun mot de repos clair, on compte les bits à 1 : un lot POCSAG
         * normal a une densité de 1 proche de 50%, l'inverse aussi, mais la
         * synchro IDLE est le seul repère fiable. On utilise le premier mot
         * corrigeable comme départage. */
        if (inv > plain) neg = 2u;
        else if (plain > inv) neg = 1u;
        else {
            /* Égalité : on essaie de corriger chaque mot et on regarde
             * le bit de données (bit 31) du premier mot valide. */
            neg = 1u;
            for (unsigned i = 0; i < md.n; i++) {
                uint32_t c = md.batch[i];
                unsigned q = fix(&c);
                if (q && (c >> 31)) { neg = 1u; break; }
                if (q && !(c >> 31) && i == 0) { neg = 2u; break; }
            }
        }
    }
    for (unsigned i = 0; i < md.n; i++) {
        m->word = (uint8_t)i;
        codeword(m, (neg == 2u && md.batch[i] != MODEM_LOST) ? ~md.batch[i] : md.batch[i]);
    }
    md.n = 0;
    md.neg = (uint8_t)neg;              /* gardé si la trame suivante s'enchaîne */
}

/* Premier lot d'une trame : du bruit pris pour une synchro ? Un mot au hasard paraît
 * corrigeable une fois sur quatre, il en faut donc plus de la moitié. */
static bool modem_noise(void) {
    unsigned bad = 0;
    for (unsigned i = 0; i < md.n; i++) {
        uint32_t c = md.batch[i];
        if (!fix(&c)) bad++;
    }
    return bad * 4u >= md.n * 3u;
}

/* Un mot de la FIFO : premier octet reçu dans le poids faible. */
static void modem_word(sl_t *m, uint16_t w) {
    w = (uint16_t)(w << 8 | w >> 8);
    if (md.over) return;
    if (!md.half) { md.hi = w; md.half = 1; return; }
    md.half = 0;
    const uint32_t v = (uint32_t)md.hi << 16 | w;
    if (md.syncLeft) {
        md.syncLeft = 0;
        const unsigned e = ones(v ^ SYNC);
        if (e > MODEM_SYNC_ERR && e < 32u - MODEM_SYNC_ERR) {
            md.over = 1;                /* la suite est du bruit */
            closePage(m);
        } else {
            md.neg = e > 16u ? 2u : 1u;
        }
        return;
    }
    md.batch[md.n++] = v;
    if (md.first && md.n == BATCH_WORDS) {
        md.first = 0;
        if (modem_noise()) {
            md.n = 0;
            md.over = 1;
            closePage(m);
            return;
        }
    }
    if (md.n == BATCH_WORDS) { modem_flush(m); md.syncLeft = 1; }
}

/* La trame est finie : le mot de code qu'elle laisse de côté. */
static void modem_frame_end(sl_t *m) {
    if (md.n == BATCH_WORDS - 1u && !md.over) {
        md.batch[md.n++] = MODEM_LOST;
        modem_flush(m);
    }
}

/* Ce qui est lu d'un lot coupé. */
static void modem_pending(sl_t *m) {
    if (md.n) modem_flush(m);
    md.half = md.syncLeft = md.over = 0;
}

static bool modem_strong(uint16_t channel) {
    return ((uint32_t)pocsag_read_rssi() << 4) >= g_floor[channel] + ((uint32_t)CARRIER_MARGIN << 4);
}

static bool pocsag_carrier(uint16_t channel) {
    if (gGlobalSysTickCounter - g_dudAt >= DUD_TICKS) {
        g_dudAt = gGlobalSysTickCounter;
        for (unsigned i = 0; i <= MR_CHANNEL_LAST; i++) g_chan[i] &= (uint8_t)~CH_DUD;
    }
    const uint16_t rssi = pocsag_read_rssi();
    uint8_t *c = &g_chan[channel];
    uint16_t *f = &g_floor[channel];
    g.lastRssi = rssi;
    if (!(*c & CH_LOOKS)) {
        *f = (uint16_t)(rssi << 4);
        (*c)++;
        return false;
    }
    const int32_t d = (int32_t)(rssi << 4) - (int32_t)*f;
    if ((*c & CH_LOOKS) < LEARN) {
        (*c)++;
    } else if (d >= (int32_t)(CARRIER_MARGIN << 4)) {
        if (*c & CH_DUD) return false;
        for (unsigned i = 1; i < CARRIER_LOOKS; i++) {
            SYSTEM_DelayMs(2);
            if (!modem_strong(channel)) return false;
        }
        return true;
    } else {
        *c &= (uint8_t)~CH_DUD;         /* la porteuse est retombée */
    }
    if (d < 0) *f = (uint16_t)(*f + d / 2 / (((*c & CH_LOOKS) < LEARN) ? 1 : 4));
    else if (d < (int32_t)(NOISE_CAP << 4)) *f = (uint16_t)(*f + (d >> 3));
    return false;
}

/* Une porteuse : 1200 bauds puis 512 (l'inverse là où le dernier message était à
 * 512), puis chaque trame jusqu'à la fin de l'émission. */
static bool listen(uint16_t channel) {
    sl_t *m = &g_sl[0][0];
    const uint32_t start = gGlobalSysTickCounter;
    const uint16_t ok0 = g.nOk;
    uint16_t baud = (g_chan[channel] & CH_SLOW) ? BAUD_512 : BAUD_1200;
    uint32_t tryAt = start, strongAt = start, tick = start;
    unsigned tries = 1;
    bool synced = false;

    pocsag_reset_slicer_common(m, 0, 0, baud);
    pocsag_memset(&md, 0, sizeof(md));
    md.last = start;
    md.atSync = start;
    g.restartListen = false;
    g.rxLocked = false;
    g.inListen = true;
    modem_arm(baud);

    while (!g_pocsagScanStop && !g.restartListen) {
        const uint16_t flags = modem_flags();
        uint32_t now = gGlobalSysTickCounter;
        if (flags & MODEM_INT_SYNC) {
            modem_pending(m);
            if (now - md.last > (baud == BAUD_512 ? NEXT_512 : NEXT_1200)) {
                closePage(m);           /* un lot manqué depuis : la page ne continue pas ici */
                md.neg = 0;
            }
            md.left = MODEM_WORDS;
            md.first = 1;
            md.read = 0;
            md.atSync = md.last = now;
            md.armed = 0;
            if (!synced) {
                synced = true;
                g.nHits++;
                g.rxLocked = true;
                pocsag_audio_update();
            }
            g.nSync++;
        }
        if ((flags & MODEM_INT_DONE) && md.left <= MODEM_READ_MAX) {
            /* trame finie : ses derniers mots, puis l'écoute tout de suite, la synchro du lot suivant arrive */
            for (; md.left; md.left--) modem_word(m, BK4819_ReadRegister((BK4819_REGISTER_t)0x5F));
            modem_frame_end(m);
            md.last = now;
            modem_listen();
            continue;
        }
        if (now == tick) { SYSTEM_DelayMs(1); continue; }
        tick = now;

        if (md.left) {
            /* les mots dus à cet instant, un mot de marge */
            uint32_t due = (baud == BAUD_512) ? (now - md.atSync) * 8u / 25u : (now - md.atSync) * 3u / 4u;
            due = due ? due - 1u : 0u;
            for (unsigned k = 0; k < MODEM_READ_MAX && md.read < due && md.left; k++) {
                const uint16_t w = BK4819_ReadRegister((BK4819_REGISTER_t)0x5F);
                md.read++;
                md.left--;
                md.last = now;
                modem_word(m, w);
            }
            if (md.over) { md.over = 0; modem_arm(baud); }
            else if (!md.left) modem_frame_end(m);
        } else if (!md.armed) {
            modem_listen();
            md.armed = 1;
        }

        houseSlow();
        if (modem_strong(channel)) strongAt = now;
        if (md.left) continue;          /* une trame se termine seule : jamais coupée */
        if (now - start >= MAX_TICKS) break;
        if (now - strongAt >= LOST_TICKS) break;
        if (synced) {
            if (now - md.last >= (baud == BAUD_512 ? END_512 : END_1200)) break;
        } else if (now - tryAt >= (baud != BAUD_512 ? TRY_1200 : tries < 2u ? TRY_512_FIRST : TRY_512)) {
            if (tries++ >= 2u) { g_chan[channel] |= CH_DUD; break; }
            baud = (baud == BAUD_512) ? BAUD_1200 : BAUD_512;
            tryAt = now;
            modem_arm(baud);
        }
    }

    if (!g.restartListen) {
        modem_pending(m);
        closePage(m);
        g.nWords += m->ok;
    }
    if (g.nOk != ok0) {
        if (baud == BAUD_512) g_chan[channel] |= CH_SLOW;
        else g_chan[channel] &= (uint8_t)~CH_SLOW;
    }
    modem_off();
    g.rxLocked = false;
    pocsag_audio_update();
    g.inListen = false;
    return g.restartListen;
}
#endif

static uint16_t g_rx30 POCSAG_RAM;

static void pocsag_tune(uint32_t f) {
    BK4819_SetFrequency(f);
    BK4819_PickRXFilterPathBasedOnFrequency(f);
    BK4819_WriteRegister(BK4819_REG_30, 0x200);
    BK4819_WriteRegister(BK4819_REG_30, g_rx30);
}

/* ============================================================
 * APP_RunPocsagScan
 * ============================================================ */
void APP_RunPocsagScan(void) {
    g_pocsagScanStop = false;
    pocsag_memset(&g, 0, sizeof(g));
    g.showNames = 1;
    g.showScan = true;
    g.filterOn = true;
    pocsag_ram_wipe();

    g.nCh = pocsag_channel_count();
    const uint16_t first_channel = pocsag_next_channel(MR_CHANNEL_LAST);
    if (first_channel == UINT16_MAX) {
        UI_DisplayClear();
        UI_PrintStringSmallBold("NO MEMORY CHANNELS", 0, 0, 2);
        ST7565_BlitFullScreen();
        SYSTEM_DelayMs(1500);
        g_pocsagScanStop = true;
        gRequestDisplayScreen = DISPLAY_MAIN;
        return;
    }

    const uint16_t r2b = BK4819_ReadRegister((BK4819_REGISTER_t)REG_2B);
    const uint16_t r73 = BK4819_ReadRegister((BK4819_REGISTER_t)REG_73);
    const uint16_t r48 = BK4819_ReadRegister((BK4819_REGISTER_t)REG_48);

    AUDIO_AudioPathOff();
#ifdef ENABLE_POCSAG_PA8
    BOARD_SetPocsagAudioInput(true);
#endif
    const uint32_t first_freq = pocsag_channel_freq(first_channel);
    g.current_channel = first_channel;
    g.current_freq = first_freq;

    BK4819_ToggleGpioOut(BK4819_GPIO0_PIN28_RX_ENABLE, true);
    BK4819_SetFrequency(first_freq);
    BK4819_PickRXFilterPathBasedOnFrequency(first_freq);
    BK4819_SetFilterBandwidth(BK4819_FILTER_BW_WIDE, false);
    BK4819_RX_TurnOn();
    g_rx30 = BK4819_ReadRegister(BK4819_REG_30);
#ifdef ENABLE_POCSAG_PA8
    BK4819_WriteRegister((BK4819_REGISTER_t)REG_2B, (uint16_t)((r2b | 0x0700u) & ~0x0007u));
#else
    BK4819_WriteRegister((BK4819_REGISTER_t)REG_2B, 0x0500u);   /* sans passe-haut 300 Hz ni désaccentuation */
    pocsag_memset(g_floor, 0, sizeof(g_floor));
    pocsag_memset(g_chan, 0, sizeof(g_chan));
    g_dudAt = gGlobalSysTickCounter;
    const uint16_t r43 = BK4819_ReadRegister((BK4819_REGISTER_t)0x43);
    BK4819_WriteRegister((BK4819_REGISTER_t)0x43, 0x7E28u);     /* filtre radio plus large que WIDE */
    modem_open();
#endif
    BK4819_WriteRegister((BK4819_REGISTER_t)REG_73, (uint16_t)(r73 | 0x0010u));
    BK4819_SetAF(BK4819_AF_FM);
    BACKLIGHT_TurnOn();
#ifdef ENABLE_POCSAG_PA8
    g_cyc_base = APP_CYC_DIAGNOSTIC_START - pocsag_cycles_raw();
#endif
    g.redraw = REDRAW_ON;

    g.rssiFloor = 0;
    g.rssiCalCount = 0;
    g.rssiFloorSet = false;
    g.lastRssi = 0;
    g.repKey = 0;
    g.repNext = 0;
    g.invalidAt = 0;
    g.keyDown = false;
    g.hasUnread = false;
    g.audioOn = false;
    g.audioActive = false;
    g.filterOn = true;
    g.led = 0;
    g.rxLocked = false;
    g.rxLed = false;
    g.inListen = false;
    g.ledNextMs = pocsag_ticks_ms() + LED_ON_SCAN_MS;
    g.showScan = true;
    pocsag_memset(g_seen, 0, sizeof(g_seen));

    uint32_t tuned = first_freq;
#ifndef ENABLE_POCSAG_PA8
    uint32_t scanDrawn = 0;
#endif
    pocsag_settle();

    uint16_t channel = first_channel;
    while (!g_pocsagScanStop) {
        uint32_t freq = pocsag_channel_freq(channel);
        if (!freq) {
            channel = pocsag_next_channel(channel);
            if (channel == UINT16_MAX) {
                SYSTEM_DelayMs(50);
                channel = pocsag_next_channel(MR_CHANNEL_LAST);
            }
            continue;
        }

        g.current_channel = channel;
        g.current_freq = freq;
        g.mikeMode = g.alphaEnabled && pocsag_alpha_frequency(freq);
        if (g.current_freq != tuned) {
            tuned = g.current_freq;
            pocsag_tune(tuned);
            pocsag_settle();
        }

#ifdef ENABLE_POCSAG_PA8
        const uint16_t rssi = pocsag_read_rssi();
        g.lastRssi = rssi;

        if (g.rssiCalCount < POCSAG_RSSI_CAL_CHANNELS) {
            if (g.rssiCalCount == 0 || rssi < g.rssiFloor)
                g.rssiFloor = rssi;
            g.rssiCalCount++;
            g.rssiFloorSet = true;
        }

        if (g.rssiFloorSet &&
            rssi <= (uint16_t)g.rssiFloor + POCSAG_RSSI_SKIP_MARGIN) {
#else
        if (!pocsag_carrier(channel)) {
#endif
#ifdef ENABLE_POCSAG_PA8
            g.redraw |= REDRAW_ON;
#else
            if (pocsag_ticks_ms() - scanDrawn >= SCAN_DRAW_MS) {
                scanDrawn = pocsag_ticks_ms();
                g.redraw |= REDRAW_ON;
            }
#endif
            /* house() seulement si nécessaire : le redraw est déjà throttlé */
            if (g.redraw || g.hasUnread || g.keyDown) house();
            if (g.restartListen) {
                g.restartListen = false;
                g.mikeMode = g.alphaEnabled && pocsag_alpha_frequency(freq);
                continue;
            }
            channel = pocsag_next_channel(channel);
            continue;
        }

#ifdef ENABLE_POCSAG_PA8
        uint32_t dwell = POCSAG_DWELL_MIN_MS;
        if (rssi > (uint16_t)g.rssiFloor + 2u * POCSAG_RSSI_SKIP_MARGIN)
            dwell = POCSAG_DWELL_MAX_MS;
#endif

        const uint16_t before = g.nOk;
#ifdef ENABLE_POCSAG_PA8
        const bool restart = listen(dwell);
#else
        const bool restart = listen(channel);
#endif
        if (g.nOk != before) {
            g.cur = 0; g.top = 0;
            g_cur_valid = false;
            g.led = 0;
            g.showScan = false;
            g.redraw |= REDRAW_FRAME;
        }
        house();
        if (restart || g.restartListen) {
            g.restartListen = false;
            g.mikeMode = g.alphaEnabled && pocsag_alpha_frequency(freq);
            continue;
        }
        channel = pocsag_next_channel(channel);
        if (channel == UINT16_MAX) {
            SYSTEM_DelayMs(50);
            channel = pocsag_next_channel(MR_CHANNEL_LAST);
        }
    }

    AUDIO_AudioPathOff();
    g.audioActive = false;
#ifdef ENABLE_POCSAG_PA8
    BOARD_SetPocsagAudioInput(false);
#else
    modem_close();
    BK4819_WriteRegister((BK4819_REGISTER_t)0x43, r43);
#endif
    BK4819_SetAF(BK4819_AF_MUTE);
    BK4819_WriteRegister((BK4819_REGISTER_t)REG_2B, r2b);
    BK4819_WriteRegister((BK4819_REGISTER_t)REG_73, r73);
    BK4819_WriteRegister((BK4819_REGISTER_t)REG_48, r48);
    BK4819_ToggleGpioOut(BK4819_GPIO6_PIN2_GREEN, false);
    BK4819_ToggleGpioOut(BK4819_GPIO5_PIN1_RED, false);
    pocsag_ram_wipe();
    RADIO_SetupRegisters(true);             /* fréquence, filtre et squelch du VFO */
    gRequestDisplayScreen = DISPLAY_MAIN;
    BACKLIGHT_TurnOn();
}

#endif /* ENABLE_POCSAG */