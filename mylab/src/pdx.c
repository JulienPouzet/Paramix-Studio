/*
 * My Lab firmware on the Tamagotchi Paradise: board adapter (mameise).
 *
 * pdx_lcd: replaces the My Lab panel init. Sets the Paradise pins (panel on
 * the alternate SPI0 pin group, buttons A/B/C/wheel button as inputs with
 * pull-up, panel power and CS), resets the panel and sends the Paradise panel
 * init. The loader and the game run with their watchdogs on: every wait feeds
 * them. The backlight stays off until the game shows its first picture.
 *
 * pdx_present (game only): replaces the My Lab frame push. Wheel button: our
 * settings screen. Picture CROP, SCROLL (CROP moved with the wheel), FIT,
 * SMOOTH (FIT with the pixels mixed), STRETCH (the whole screen) or ZOOM
 * (between FIT and CROP, set with the wheel), bands around a smaller picture,
 * battery in a band, sound on or off, flash screen. The picture is turned by
 * us and sent line by line as the panel scans, from a blanking on (no tear on
 * a still picture or a fade, only a little while the wheel moves it). The settings live in the flash sector 0xE00000 (written with the
 * game's own flash routines).
 *
 * pdx_start_check: at switching on, C held for a second starts our flash app
 * from the rescue block (0xFF0000), so the Studio can always write again over
 * UART, without opening the device.
 *
 * Only registers and constants, no .data/.bss, position independent. The few
 * run time values sit in the mailbox RAM (0x20000E00).
 * License: GNU GPL version 3 or later.
 */
typedef unsigned int u32; typedef unsigned short u16; typedef unsigned char u8;
#define REG(a) (*(volatile u32*)(a))
#define BB(reg,bit) (*(volatile u32*)(0x42000000u + (((u32)(reg)-0x40000000u)<<5) + ((u32)(bit)<<2)))
#define GPIO0 0x40018000u
#define GPIO1 0x40019000u
#define GPIO2 0x4001A000u
#define PANEL 0x4000E000u
#define PDX_MAIN 0x100DF000u   /* this block in the game's XIP window (flash 0x1F0000) */
#ifndef MADCTL
#define MADCTL 0x68u   /* BGR, rows/columns exchanged, columns mirrored: turned 90 degrees clockwise */
#endif
#define MAD_UP 0x08u   /* the Paradise's own direction (our screens) */

/* the watchdogs of the loader and the game */
void pdx_wdt(void){ REG(0x4000800Cu)=0x5AFA55AAu; REG(0x4000900Cu)=0x5AFA55AAu; }
static void udelay(volatile u32 n){ while(n--) __asm__ volatile("nop"); }
static void ms(u32 n){ while(n--){ pdx_wdt(); udelay(16000u); } }
#define MS(x) ms((u32)(x))

/* two bit fields per pin (mode 0x08, pull 0x34) */
static void field2(u32 reg, u32 pin, u32 v){ u32 r=REG(reg); r&=~(3u<<(2*pin)); r|=(v&3u)<<(2*pin); REG(reg)=r; }

/* pulls as on the Paradise: buttons up (P0.8..P0.11), port 1 like the Paradise firmware */
void pdx_pulls(void){
  for(u32 p=8;p<12;p++) field2(GPIO0+0x34,p,1);
  REG(GPIO1+0x34)=0x55540140u;
}
static void pads(void){
  for(u32 p=8;p<12;p++){ BB(GPIO0+0x04,p)=0; field2(GPIO0+0x08,p,0); field2(GPIO0+0x34,p,1); }
  BB(GPIO0+0x00,4)=1; BB(GPIO0+0x04,4)=1;
  BB(GPIO0+0x00,5)=0; BB(GPIO0+0x04,5)=1;
  BB(GPIO1+0x00,5)=0; BB(GPIO1+0x04,5)=1; field2(GPIO1+0x08,5,2);
  BB(GPIO1+0x00,9)=0; BB(GPIO1+0x04,9)=1; field2(GPIO1+0x08,9,2);
  field2(GPIO1+0x08,6,1); field2(GPIO1+0x08,8,1);
  BB(GPIO1+0x04,10)=0; field2(GPIO1+0x08,10,1);
  REG(GPIO1+0x34)=0x55540140u;
  REG(0x45000020u) |= 2u;   /* SPI0 on the alternate pin group (P1), as on the Paradise */
}

/* ---- backlight: P0.7, PWM of CT32B2, high is light ----
 * Off: P0.7 a GPIO output, low (as an input the board pulls it up, and a panel in reset or asleep is white).
 * Timer 2 is not touched there: its clock may still be off (start check). */
#define CT2 0x40002000u
static void backlight(void){
  REG(0x45000020u) |= 0x40u;
  field2(GPIO0+0x08,7,2);
  REG(CT2+0x00)=0; REG(CT2+0x34)=0;
  REG(CT2+0x18)=0; REG(CT2+0x1C)=0; REG(CT2+0x20)=0; REG(CT2+0x24)=0; REG(CT2+0x14)=0;
  REG(CT2+0x00)=2; REG(CT2+0x08)=0; REG(CT2+0x00)=0;
  REG(CT2+0x14)=0x400u; REG(CT2+0x24)=0x17700u; REG(CT2+0x1C)=0; REG(CT2+0x14)=0;
  REG(CT2+0x34)=0x00200002u; REG(CT2+0x00)=2; REG(CT2+0x3C)=0x1Fu; REG(CT2+0x00)=1;
}
static void backlight_off(void){ BB(GPIO0+0x00,7)=0; BB(GPIO0+0x04,7)=1; field2(GPIO0+0x08,7,0); }

#define SPI_CTRL REG(PANEL+0x00)
#define SPI_STAT REG(PANEL+0x0C)
#define SPI_DATA REG(PANEL+0x1C)
#define SPIWAIT 200000u
static void spi_init(void){
  SPI_CTRL &= ~(1u<<18);
  REG(PANEL+0x04) &= ~6u; REG(PANEL+0x04) &= ~1u;
  SPI_CTRL &= ~0x10u; SPI_CTRL &= ~0x08u;
  REG(PANEL+0x20)=0;
  SPI_CTRL = (SPI_CTRL & ~0xF00u) | 0x700u;
  REG(PANEL+0x24) |= 0x80000000u;
  REG(PANEL+0x24) &= ~0xFF0000u;
  REG(PANEL+0x24) |= 0x80000000u;
  REG(PANEL+0x24) &= ~0xFFu;
  SPI_CTRL |= 1u;
  SPI_CTRL |= 0xC0u;
}
static void spi_put(u32 b){ for(u32 g=0; (SPI_STAT & 2u) && g<SPIWAIT; g++){} SPI_DATA=b; }
static void spi_end(void){ udelay(8); for(u32 g=0; (SPI_STAT & 0x10u) && g<SPIWAIT; g++){} SPI_CTRL |= 0xC0u; }
static void spi_tx(const u8* p, u32 n){ for(u32 i=0;i<n;i++) spi_put(p[i]); spi_end(); }
static void cmd(u8 c, const u8* par, u32 n){
  SPI_CTRL = (SPI_CTRL & ~0xF00u) | 0x700u;   /* 8 bit, as at the panel init */
  BB(GPIO0+0x00,5)=0; spi_tx(&c,1);
  if(n){ BB(GPIO0+0x00,5)=1; spi_tx(par,n); BB(GPIO0+0x00,5)=0; }
}
static void cmd1(u8 c, u8 v){ cmd(c,&v,1); }
static void win(u32 c0, u32 c1, u32 r0, u32 r1){
  u8 a[4]={0,(u8)c0,0,(u8)c1}, b[4]={0,(u8)r0,0,(u8)r1};
  cmd(0x2a,a,4); cmd(0x2b,b,4);
}
/* data phase: RAMWR, then pixels with spi_put, then px_end */
static void px_begin(void){ SPI_CTRL = (SPI_CTRL & ~0xF00u) | 0x700u; u8 c=0x2c; BB(GPIO0+0x00,5)=0; spi_tx(&c,1); BB(GPIO0+0x00,5)=1; }
static void px_end(void){ spi_end(); BB(GPIO0+0x00,5)=0; }
static void px(u32 v){ spi_put(v>>8); spi_put(v&255u); }

/* Paradise panel init (from our flash app), turned */
static const u8 init_tab[] = {
  0x36,1,MADCTL, 0x3a,1,0x05, 0x26,1,0x01, 0x20,0,
  0xb1,3,0x08,0x3b,0x3b, 0xb2,3,0x08,0x3b,0x3b, 0xb3,6,0x08,0x3b,0x3b,0x08,0x3b,0x3b,
  0xb4,1,0x03, 0xc0,3,0xe0,0x00,0x84, 0xc1,1,0xc4, 0xc2,2,0x0d,0x00, 0xc3,2,0x8d,0x2a,
  0xc4,2,0x8d,0xee, 0xc5,1,0x06,
  0xe0,16,0x0d,0x17,0x16,0x28,0x3f,0x39,0x30,0x31,0x2c,0x28,0x2f,0x39,0x00,0x04,0x01,0x10,
  0xe1,16,0x0a,0x15,0x18,0x25,0x3f,0x37,0x2e,0x30,0x2f,0x2c,0x33,0x3f,0x00,0x03,0x04,0x10,
  0x35,1,0x00,
  0 };
/* the game's window in the turned direction: logical columns are the panel rows (offset 1), rows the columns (offset 2) */
static void win_crop(void){ win(1,128,2,129); }
static void r_clear_all(void){
  cmd1(0x36,MAD_UP); win(2,129,1,128); px_begin(); for(u32 i=0;i<128u*128u;i++){ if(!(i&1023u)) pdx_wdt(); px(0); } px_end();
}

/* ---- run time values in the mailbox RAM ---- */
#define ST ((volatile u32*)0x20000E00u)
#define ST_MAGIC 0x32525850u   /* "PXR2" */
enum { S_MAGIC, S_SET, S_WHEEL, S_FRAMES, S_SHOWN, S_BATMV, S_PANEL, S_LIGHT, S_TEOFF,
       S_ENC, S_DIR, S_EDGES, S_PAN, S_ZACC, S_ZSAVE };
#define PANEL_UP 0x4C4E4150u   /* "PANL": the loader has just set the panel up */
/* settings: bit 0 FIT, 1 battery, 2 sound off, 3 the other of the two (SCROLL, SMOOTH), 4 STRETCH, 5 ZOOM,
 * 6-7 bands, 8-11 zoom level */
#define SET_FIT 1u
#define SET_BAT 2u
#define SET_MUTE 4u
#define SET_ALT 8u
#define SET_STR 16u
#define SET_ZOOM 32u
#define SET_MASK 0xFFFu
#define BANDS(s) (((s)>>6)&3u)   /* 0 black, 1 grey, 2 blue, 3 ambient */
#define ZLEV(s) (((s)>>8)&15u)   /* 0..8: the 160 - 4 x level middle columns on the 128 of the screen */
#define FLASH_SET 0x60E00000u
#define SET_MAGIC 0x31535850u  /* "PXS1" */

static u32 settings(void){
  if(ST[S_MAGIC]!=ST_MAGIC){
    const volatile u32* f=(const volatile u32*)FLASH_SET;
    ST[S_SET] = f[0]==SET_MAGIC ? (f[1] & SET_MASK) : 0u;
    ST[S_WHEEL]=0; ST[S_FRAMES]=0; ST[S_SHOWN]=0xFFu; ST[S_BATMV]=0; ST[S_TEOFF]=0;
    ST[S_ENC]=0xFFu; ST[S_DIR]=0; ST[S_EDGES]=0; ST[S_PAN]=16u; ST[S_ZACC]=0; ST[S_ZSAVE]=0;
    ST[S_MAGIC]=ST_MAGIC;
  }
  return ST[S_SET];
}
static u32 saved(void){ const volatile u32* f=(const volatile u32*)FLASH_SET; return f[0]==SET_MAGIC ? (f[1] & SET_MASK) : 0xFFFFFFFFu; }
/* the game's flash routines (core, v1.0.00): erase 4 KB, program */
typedef u32 (*erase_f)(u32, u32, u32);
typedef u32 (*prog_f)(u32, u32, u32, u32, u32);
static void settings_save(u32 s){
  if(s==saved()) return;
  u32 buf[64];
  for(u32 i=0;i<64u;i++) buf[i]=0xFFFFFFFFu;
  buf[0]=SET_MAGIC; buf[1]=s;
  u32 pm; __asm__ volatile("mrs %0, primask\n cpsid i" : "=r"(pm) :: "memory");
  ((erase_f)0x34D1u)(0, FLASH_SET, 1);
  ((prog_f)0x3949u)(0, FLASH_SET, 256, (u32)buf, 1);
  __asm__ volatile("msr primask, %0" :: "r"(pm) : "memory");
}

/* ---- 5x7 letters, our own ---- */
static const u8 font[][5] = {
  {0x7e,0x11,0x11,0x11,0x7e},{0x7f,0x49,0x49,0x49,0x36},{0x3e,0x41,0x41,0x41,0x22},{0x7f,0x41,0x41,0x22,0x1c},
  {0x7f,0x49,0x49,0x49,0x41},{0x7f,0x09,0x09,0x09,0x01},{0x3e,0x41,0x49,0x49,0x7a},{0x7f,0x08,0x08,0x08,0x7f},
  {0x00,0x41,0x7f,0x41,0x00},{0x20,0x40,0x41,0x3f,0x01},{0x7f,0x08,0x14,0x22,0x41},{0x7f,0x40,0x40,0x40,0x40},
  {0x7f,0x02,0x0c,0x02,0x7f},{0x7f,0x04,0x08,0x10,0x7f},{0x3e,0x41,0x41,0x41,0x3e},{0x7f,0x09,0x09,0x09,0x06},
  {0x3e,0x41,0x51,0x21,0x5e},{0x7f,0x09,0x19,0x29,0x46},{0x46,0x49,0x49,0x49,0x31},{0x01,0x01,0x7f,0x01,0x01},
  {0x3f,0x40,0x40,0x40,0x3f},{0x1f,0x20,0x40,0x20,0x1f},{0x3f,0x40,0x38,0x40,0x3f},{0x63,0x14,0x08,0x14,0x63},
  {0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43},
  {0x3e,0x51,0x49,0x45,0x3e},{0x00,0x42,0x7f,0x40,0x00},{0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4b,0x31},
  {0x18,0x14,0x12,0x7f,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3c,0x4a,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
  {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1e},
  {0x00,0x60,0x60,0x00,0x00},{0x23,0x13,0x08,0x64,0x62},{0x00,0x36,0x36,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},
  {0x02,0x01,0x51,0x09,0x06},{0x00,0x7f,0x3e,0x1c,0x08}};
static int glyph(char c){
  if(c>='A'&&c<='Z') return c-'A';
  if(c>='0'&&c<='9') return 26+c-'0';
  switch(c){ case '.':return 36; case '%':return 37; case ':':return 38; case '-':return 39; case '?':return 40; case '>':return 41; }
  return -1;
}
/* ---- battery (as the Paradise firmware measures it, see emu/src/emu/batt.h) ---- */
static u32 bat_mv(void){
  REG(0x45000100u) |= 1u << 12;
  REG(0x4003A000u) = (REG(0x4003A000u) & ~0xE000u) | 0x8000u;
  REG(0x4003A004u) |= 0x8000u;
  u32 sum=0, n=0;
  for(int i=0;i<8;i++){
    REG(0x4003A004u) |= 1u;
    u32 t=0; while(!(REG(0x4003A004u) & 2u) && ++t<100000u){}
    if(t>=100000u) break;
    sum += (REG(0x4003A008u)>>6) & 0x3FFu; n++;
  }
  return n ? sum*3300u/(n*1024u) : 0u;
}
static u32 bat_pct(u32 mv){ return mv>=3000u ? 100u : mv<=2200u ? 0u : (mv-2200u)*100u/800u; }
static void bat_text(char* s, u32 mv){
  u32 k=0, p=bat_pct(mv);
  if(!mv){ s[0]='?'; s[1]=0; return; }
  s[k++]=(char)('0'+mv/1000u); s[k++]='.'; s[k++]=(char)('0'+(mv/100u)%10u); s[k++]=(char)('0'+(mv/10u)%10u); s[k++]='V'; s[k++]=' ';
  if(p>=100u) s[k++]='1';
  if(p>=10u) s[k++]=(char)('0'+(p/10u)%10u);
  s[k++]=(char)('0'+p%10u); s[k++]='%'; s[k]=0;
}

/* ---- the game's own driver (v1.0.00, game XIP) ---- */
typedef u32 (*ready_f)(u32);
typedef void (*cfg_f)(u32);
#define GAME_SPI_CFG 0x10068B57u
typedef void (*pwm_off_f)(u32, u32);
#define GAME_READY 0x10068B43u
#define SPI_HANDLE 0x1801C920u
/* ---- while the game runs, everything goes through the game's own display driver ----
 * (on the device our own register writes did not reach the panel properly once the game had set up its DMA).
 * Commands byte by byte as the game's panel init does (8 bit, D/C on P0.5), pixels by the game's DMA (16 bit). */
typedef u32 (*tx_f)(u32, u32, u32, u32);
typedef u32 (*gpio_f)(u32, u32, u32, u32);
typedef u32 (*dma_f)(u32, u32, u32);
typedef void (*ramwr_f)(void);
#define G_TX 0x10068B4Du
#define G_GPIO 0x10068AADu
#define G_DMA 0x10068B61u
#define G_RAMWR 0x10014DC5u
static void wait_idle(void){ for(u32 g=0; ((ready_f)GAME_READY)(SPI_HANDLE)!=1u && g<4000000u; g++){} }
static void g_width(u32 w){ wait_idle(); *(volatile u8*)(SPI_HANDLE+26u)=(u8)w; ((cfg_f)GAME_SPI_CFG)(SPI_HANDLE); wait_idle(); }
static void g_byte(u32 b, u32 dc){
  volatile u16 h=(u16)b;
  ((gpio_f)G_GPIO)(5,1,2,dc);
  ((tx_f)G_TX)(SPI_HANDLE,(u32)&h,1,0);
  wait_idle();
}
static void g_cmd(u8 c, const u8* p, u32 n){ g_width(8); g_byte(c,0); for(u32 i=0;i<n;i++) g_byte(p[i],1); }
static void g_cmd1(u8 c, u8 v){ g_cmd(c,&v,1); }
static void g_win(u32 c0, u32 c1, u32 r0, u32 r1){
  u8 a[4]={0,(u8)c0,0,(u8)c1}, b[4]={0,(u8)r0,0,(u8)r1};
  g_cmd(0x2a,a,4); g_cmd(0x2b,b,4);
}
static void g_ramwr(void){ ((ramwr_f)G_RAMWR)(); }   /* leaves the width at 8 bit */
/* pixels, the width already 16 bit: the DMA started, not waited for */
static void g_dma(const u16* buf, u32 n){
  ((gpio_f)G_GPIO)(5,1,2,1);
  ((dma_f)G_DMA)(SPI_HANDLE,(u32)buf,n);
}
static void g_px(const u16* buf, u32 n){ g_width(16); g_dma(buf,n); wait_idle(); }
static void fill_rows(u32 y0, u32 y1, u32 c){
  u16 b[128]; for(u32 i=0;i<128u;i++) b[i]=(u16)c;
  g_win(2,129,1+y0,1+y1); g_ramwr();
  for(u32 y=y0;y<=y1;y++) g_px(b,128);
}
static void clear_all(void){ g_cmd1(0x36,MAD_UP); fill_rows(0,127,0); }
/* one text line of 8 rows at row y (our direction), colours fg/bg, from x0 */
static void text_row(u32 y, const char* s, u32 fg, u32 bg, u32 x0){
  u16 b[128];
  g_win(2,129,1+y,1+y+7); g_ramwr();
  for(u32 r=0;r<8u;r++){
    const char* p=s; u32 col=0; int g=-1; u16* o=b;
    for(u32 xx=0;xx<128u;xx++){
      u32 on=0;
      if(xx>=x0 && *p){
        if(col==0) g=glyph(*p);
        if(col<5u && g>=0 && r<7u) on=(font[g][col]>>r)&1u;
        if(++col==6u){ col=0; p++; }
      }
      o[xx]=(u16)(on?fg:bg);
    }
    g_px(b,128);
  }
}

/* buttons: 1 while pressed */
static u32 keys(void){ u32 d=REG(GPIO0+0x00); return (~d>>8) & 0xFu; }   /* bit 0 wheel, 1 A, 2 C, 3 B */
#define K_WHEEL 1u
#define K_A 2u
#define K_C 4u
#define K_B 8u
static void wait_free(void){ for(u32 n=0;n<3u;){ MS(10); n = keys() ? 0 : n+1u; } }
static u32 wait_key(void){ u32 k; while(!(k=keys())) MS(10); MS(20); return k; }

/* ---- the wheel: P2.0/P2.1, quadrature, 4 edges a detent ----
 * The game sets both pins to another mode, where the data register does not follow them: they are made GPIO
 * inputs with pull-up again at each use. A detent runs through its 4 states within a few ms, too fast to be read
 * once a frame: the GPIO2 interrupt (IRQ 28, unused by the game) counts the edges. The Studio points its vector
 * in the game's PRAM to pdx_wheel_irq (entry +32). It is only switched on when the vector does point there (on
 * the game's default handler it would hang), else the wheel is read once a frame. */
#define WHEEL_IRQ (1u<<28)
#define WHEEL_VEC (PDX_MAIN+32u+1u)
static void wheel_edge(u32 n){
  static const signed char qd[16]={0,-1,1,0,1,0,0,-1,-1,0,0,1,0,1,-1,0};
  u32 l=ST[S_ENC];
  if(l<4u && n!=l){
    int d=qd[(l<<2)|n];
    if(d) ST[S_DIR]=(u32)d; else d=2*(int)ST[S_DIR];   /* a state skipped: two edges the last way */
    ST[S_EDGES]=(u32)((int)ST[S_EDGES]+d);
  }
  ST[S_ENC]=n;
}
void pdx_wheel_irq(void){ REG(GPIO2+0x20)=3u; wheel_edge(REG(GPIO2) & 3u); }   /* cleared first: no edge lost */
static void wheel_on(void){
  field2(GPIO2+0x08,0,0); field2(GPIO2+0x08,1,0); REG(GPIO2+0x04) &= ~3u; field2(GPIO2+0x34,0,1); field2(GPIO2+0x34,1,1);
  if((REG(0xE000E100u) & WHEEL_IRQ) && (REG(GPIO2+0x18) & 3u)) return;
  u32 n=REG(GPIO2) & 3u;
  if(((const volatile u32*)REG(0xE000ED08u))[16u+28u]!=WHEEL_VEC){ wheel_edge(n); return; }
  ST[S_ENC]=n;
  REG(GPIO2+0x0C) &= ~3u; REG(GPIO2+0x10) |= 3u; REG(GPIO2+0x20)=3u; REG(GPIO2+0x18) |= 3u;   /* both edges */
  REG(0xE000E280u)=WHEEL_IRQ; REG(0xE000E100u)=WHEEL_IRQ;
}
/* the edges since the last call, + one way, - the other */
static int wheel_step(void){
  wheel_on();
  u32 pm; __asm__ volatile("mrs %0, primask\n cpsid i" : "=r"(pm) :: "memory");
  int d=(int)ST[S_EDGES]; ST[S_EDGES]=0;
  __asm__ volatile("msr primask, %0" :: "r"(pm) : "memory");
  return d;
}

void pdx_start_flash(void);
#ifndef PDX_APPS
#define PDX_APPS 1
#endif
#if PDX_APPS
/* 1.7.7 test21 PDX_APPS: programs (the Paramix emulators) next to the My Lab firmware. The Studio puts them into the
 * free flash and writes their list here: "PXAP", count, then per program its 64 KB image (flash offset) and its name.
 * Starting one works as the Paramix stub does: image into the PRAM, restart. A program goes back with a restart,
 * that is the My Lab again. */
#define APP_TAB 0x601FF000u
#define APP_MAGIC 0x50415850u   /* "PXAP" */
#define APP_MAX 12u
static u32 apps_n(void){ const volatile u32* t=(const volatile u32*)APP_TAB; return t[0]==APP_MAGIC && t[1]<=APP_MAX ? t[1] : 0u; }
static u32 app_off(u32 i){ return ((const volatile u32*)APP_TAB)[2u+4u*i]; }
static void app_name(u32 i, char* o){ const volatile u8* n=(const volatile u8*)(APP_TAB+12u+16u*i); u32 k=0; while(k<12u && n[k]){ char c=(char)n[k]; o[k++]= c>='a'&&c<='z' ? (char)(c-32) : c; } o[k]=0; }
static int app_ok(u32 off){
  if(off<0x10000u || off>0xFE0000u || (off & 0xFFFu)) return 0;
  u32 sp=REG(0x60000000u+off), pc=REG(0x60000000u+off+4u);
  return (sp>>24)==0x18u && pc<0x10000u;
}
static void app_start(u32 off){
  if(!app_ok(off)) return;
  __asm__ volatile("cpsid i");
  REG(0xE000E010u)=0;
  for(u32 i=0;i<8u;i++){ REG(0xE000E180u+4u*i)=0xFFFFFFFFu; REG(0xE000E280u+4u*i)=0xFFFFFFFFu; }
  REG(0x45000000u)=0x8041u; REG(0x4500000Cu)=4u;   /* as the Paramix stub before its restart */
  for(u32 g=0; REG(0x4500000Cu)!=0x44u && g<0x400000u; g++){}
  for(u32 i=0;i<0x10000u;i+=4u) REG(i)=REG(0x60000000u+off+i);
  __asm__ volatile("dsb\n isb");
  REG(0xE000ED08u)=0;
  REG(0xE000ED0Cu)=(REG(0xE000ED0Cu) & 0x700u) | 0x05FA0004u;
  __asm__ volatile("dsb");
  for(;;){}
}
#endif
#define FG 0xFFFFu
#define BG 0x0000u
#define HI 0x07E0u
#if PDX_APPS
/* the program list: wheel or A next, B start, C back */
static void apps_menu(u32 n){
  u32 row=0, dirty=0xFFFu;
  fill_rows(0,127,BG);
  text_row(4,"PROGRAMS",HI,BG,40);
  text_row(118,"B START C BACK",FG,BG,22);
  for(;;){
    for(u32 i=0;i<n;i++){
      if(!(dirty & (1u<<i))) continue;
      char line[16]; line[0]= i==row ? '>' : ' '; line[1]=' '; app_name(i,line+2);
      text_row(16+i*8u,line,i==row?HI:FG,BG,4);
    }
    dirty=0;
    wait_free();
    u32 k=wait_key();
    if(k & K_C) break;
    if(k & (K_A|K_WHEEL)){ dirty |= 1u<<row; row=(row+1u)%n; dirty |= 1u<<row; }
    if(k & K_B){ fill_rows(0,127,BG); text_row(60,"STARTING",FG,BG,40); app_start(app_off(row)); dirty |= 1u<<row; }
  }
}
#endif

/* ---- picture modes ---- */
enum { M_CROP, M_SCROLL, M_FIT, M_SMOOTH, M_STRETCH, M_ZOOM, M_COUNT };
static const char mode_names[M_COUNT][9]={" CROP"," SCROLL"," FIT"," SMOOTH"," STRETCH"," ZOOM"};
static const char band_names[4][9]={" BLACK"," GREY"," BLUE"," AMBIENT"};
static const u16 band_col[4]={0x0000u,0x2945u,0x10A6u,0x0000u};
static u32 mode_of(u32 s){ return (s&SET_ZOOM) ? M_ZOOM : (s&SET_STR) ? M_STRETCH : ((s&SET_FIT)<<1)|((s&SET_ALT)>>3); }
static u32 mode_set(u32 s, u32 m){
  s&=~(SET_FIT|SET_ALT|SET_STR|SET_ZOOM);
  return m==M_ZOOM ? s|SET_ZOOM : m==M_STRETCH ? s|SET_STR : s|(m>>1)|((m&1u)<<3);
}
static u32 zoom_set(u32 s, u32 lv){ return (s&~(15u<<8))|(lv<<8); }

/* the settings screen: A next, B change, C or the wheel button back */
static void menu(void){
#if PDX_APPS
  enum { R_SCREEN, R_ZOOM, R_BANDS, R_BAT, R_SOUND, R_PROGS, R_FLASH, R_EXIT };
  static const char names[8][12] = { "SCREEN", "ZOOM", "BANDS", "BATTERY", "SOUND", "PROGRAMS", "FLASH MODE", "EXIT" };
  u32 na=apps_n(), nr=8u;
#else
  enum { R_SCREEN, R_ZOOM, R_BANDS, R_BAT, R_SOUND, R_FLASH, R_EXIT, R_PROGS=99 };
  static const char names[7][12] = { "SCREEN", "ZOOM", "BANDS", "BATTERY", "SOUND", "FLASH MODE", "EXIT" };
  u32 na=0, nr=7u;
#endif
  u32 s=settings(), row=0, mv=bat_mv();
  if(ST[S_LIGHT]){ ST[S_LIGHT]=0; backlight(); }   /* opened before the game's first picture */
  g_cmd1(0x36,MAD_UP);
  for(;;){
  fill_rows(0,127,BG);
  text_row(4,"MY LAB",HI,BG,46);
  { char bt[16], l2[24]; u32 k=0; const char* a="BATTERY "; bat_text(bt,mv); while(*a) l2[k++]=*a++; for(const char* q=bt;*q;) l2[k++]=*q++; l2[k]=0; text_row(100,l2,FG,BG,4); }
  text_row(116,"A NEXT B SET C BACK",FG,BG,7);
  u32 dirty=0xFFu, again=0;
  for(;;){
    for(u32 i=0;i<nr;i++){
      if(!(dirty & (1u<<i))) continue;
      char line[24], zs[5]; u32 k=0; const char* n=names[i];
      int off = i==R_PROGS && !na;
      line[k++]= i==row ? '>' : ' '; line[k++]=' ';
      while(*n) line[k++]=*n++;
      const char* v = i==R_SCREEN ? mode_names[mode_of(s)] : i==R_BANDS ? band_names[BANDS(s)] : i==R_BAT ? ((s&SET_BAT)?" ON":" OFF") : i==R_SOUND ? ((s&SET_MUTE)?" OFF":" ON") : off ? " NONE" : "";
      if(i==R_ZOOM){ u32 w=160u-4u*ZLEV(s); zs[0]=' '; zs[1]=(char)('0'+w/100u); zs[2]=(char)('0'+(w/10u)%10u); zs[3]=(char)('0'+w%10u); zs[4]=0; v=zs; }
      if(*v){ while(k<12u) line[k++]=' '; while(*v) line[k++]=*v++; }
      line[k]=0;
      text_row(16+i*9u,line,i==row?HI:FG,BG,4);
    }
    dirty=0;
    wait_free();
    u32 k=wait_key();
    if(k & (K_C|K_WHEEL)) break;
    if(k & K_A){ dirty |= 1u<<row; row = (row+1u) % nr; dirty |= 1u<<row; }
    if(k & K_B){
      dirty |= 1u<<row;
      if(row==R_SCREEN) s=mode_set(s,(mode_of(s)+1u)%M_COUNT);
      else if(row==R_ZOOM) s=zoom_set(s,(ZLEV(s)+1u)%9u);
      else if(row==R_BANDS) s=(s&~(3u<<6))|(((BANDS(s)+1u)&3u)<<6);
      else if(row==R_BAT) s ^= SET_BAT;
      else if(row==R_SOUND){ s ^= SET_MUTE; if(s & SET_MUTE) ((pwm_off_f)0x1001A7B1u)(7,0); }
#if PDX_APPS
      else if(row==R_PROGS){ if(!na) continue; ST[S_SET]=s; settings_save(s); apps_menu(na); again=1; break; }
#endif
      else if(row==R_FLASH){ settings_save(s); fill_rows(0,127,BG); pdx_start_flash(); }
      else break;
    }
  }
  if(!again) break;
  }
  wait_free();
  ST[S_SET]=s; ST[S_ZSAVE]=0;
  settings_save(s);
  clear_all();
  ST[S_SHOWN]=0xFFu;   /* window and bands anew */
}

/* ---- the panel's TE (P1.10, once a vertical blanking) ----
 * The game counts it in its TE interrupt (core 0x2524) and draws a frame every third one (0x10045020: count above
 * 2, set to 0, frame drawn). A picture is sent from the next blanking on: the sending, about as fast as the panel's
 * scan, then stays ahead of it. Interrupts masked: no wait (the count cannot move). No TE within about 50 ms: no
 * wait for 300 frames, then again. */
#define TE_COUNT (*(volatile u32*)0x1801BE10u)
#define TE_MAX 400000u
static void te_wait(void){
  if(ST[S_TEOFF]){ ST[S_TEOFF]--; return; }
  u32 pm; __asm__ volatile("mrs %0, primask" : "=r"(pm));
  if(pm & 1u) return;
  u32 c=TE_COUNT, g=0;
  while(TE_COUNT==c && g<TE_MAX) g++;
  if(g>=TE_MAX) ST[S_TEOFF]=300u;
}

/* RGB565 spread to 0x07E0F81F: the three channels mixed in one multiply (weights in 16ths, rounded) */
static u32 sp(u32 c){ return (c|(c<<16))&0x07E0F81Fu; }
static u32 mix(u32 u, u32 v, u32 a){ return ((u*a+v*(16u-a)+0x01004008u)>>4)&0x07E0F81Fu; }
static u16 pk(u32 m){ return (u16)(m|(m>>16)); }
static u16 darker(u16 c){ return pk((sp(c)*6u>>4)&0x07E0F81Fu); }

/* One screen line in the panel's own direction (MAD_UP): pixel x of it is on the game's line 127-x (the picture
 * turned here, not by MADCTL, so the lines go the way the panel scans). ox: the place along the game's 128 side;
 * n, W, off: the picture's size (see present). */
static void line(u16* row, const u16* buf, u32 mode, u32 ox, u32 n, u32 W, u32 off){
  static const u8 wt[4]={13,10,6,3};   /* 5 -> 4: the share of the first of two source pixels, in 16ths */
  if(mode==M_CROP || mode==M_SCROLL){
    /* 128 of the 160 lines as they are */
    const u16* p=buf+(off+127u)*128u+ox;
    for(u32 x=0; x<128u; x++, p-=128) row[x]=*p;
    return;
  }
  if(mode==M_FIT){
    /* the nearest pixel: 160 -> 128, 128 -> 102 */
    const u16* p=buf+(ox*128u+64u)/102u;
    for(u32 x=0; x<128u; x++){ u32 oy=127u-x; row[x]=p[(oy+(oy>>2))*128u]; }
    return;
  }
  if(mode==M_STRETCH){
    /* the 160 side 5 -> 4 (the mean of the pixels covered), the 128 side as it is */
    for(u32 x=0; x<128u; x++){
      u32 oy=127u-x;
      const u16* p=buf+((oy>>2)*5u+(oy&3u))*128u+ox;
      row[x]=pk(mix(sp(p[0]),sp(p[128]),wt[oy&3u]));
    }
    return;
  }
  /* SMOOTH: 5 -> 4 both ways, the mean of the pixels covered. ZOOM: the W middle lines of the 160 on the 128 of
   * the screen, the 128 side on n, two taps each way at the middle of the area covered (places in 16ths).
   * q, e: the first tap along the line and its share; r, a: the same across. */
  u32 q, e;
  if(mode==M_SMOOTH){ q=(ox>>2)*5u+(ox&3u); e=wt[ox&3u]; }
  else {
    u32 ph=(2u*ox+1u)*1024u/n - 8u;
    q=ph>>4; e=16u-(ph&15u);
    if(q>=127u){ q=126u; e=0u; }
  }
  for(u32 x=0; x<128u; x++){
    u32 oy=127u-x, r, a;
    if(mode==M_SMOOTH){ r=(oy>>2)*5u+(oy&3u); a=wt[oy&3u]; }
    else {
      u32 pv=off*16u + (2u*oy+1u)*W/16u - 8u;
      r=pv>>4; a=16u-(pv&15u);
      if(r>=159u){ r=158u; a=0u; }
    }
    const u16* p=buf+r*128u+q;
    row[x]=pk(mix(mix(sp(p[0]),sp(p[128]),a),mix(sp(p[1]),sp(p[129]),a),e));
  }
}

/* The screen lines y0 .. y1-1, top to bottom: the picture on the lines c0 .. c0+n-1, the bands (AMBIENT) above
 * and below its edge line, darker. Two line buffers: a line is worked out while the DMA sends the one before.
 * Not inlined, so its buffers are not on the stack under the settings screen. */
__attribute__((noinline)) static void push(const u16* buf, u32 mode, u32 y0, u32 y1, u32 c0, u32 n, u32 W, u32 off){
  u16 rb[2][128];
  const u16* sent=0;
  u32 k=0;
  for(u32 y=y0; y<y1; y++){
    u32 band = y<c0 || y>=c0+n;
    if(!band || y==0u || y==c0+n){   /* else a band line as the one before, sent again */
      u16* row=rb[k]; k^=1u;
      line(row,buf,mode,band ? (y ? n-1u : 0u) : y-c0,n,W,off);
      if(band) for(u32 x=0; x<128u; x++) row[x]=darker(row[x]);
      sent=row;
    }
    wait_idle();   /* the line before is out: its buffer is free again */
    g_dma(sent,128);
  }
  wait_idle();
}

static void present(const u16* buf){
  u32 s=settings();
  /* wheel button: settings screen (on the press, once) */
  u32 w = keys() & K_WHEEL;
  if(w && !ST[S_WHEEL]){ ST[S_WHEEL]=1; menu(); s=settings(); ST[S_EDGES]=0; }
  else if(!w) ST[S_WHEEL]=0;
  u32 mode=mode_of(s);
  if(mode!=M_SCROLL && mode!=M_ZOOM) ST[S_EDGES]=0;   /* turns while the wheel does nothing are dropped */
  u32 off=16u;
  if(mode==M_SCROLL){
    /* the wheel moves the 128 lines over the 160, 2 per edge */
    int pan=(int)ST[S_PAN] + 2*wheel_step();
    pan = pan<0 ? 0 : pan>32 ? 32 : pan;
    ST[S_PAN]=(u32)pan; off=(u32)pan;
  }
  if(mode==M_ZOOM){
    /* the wheel sets the level, a detent (4 edges) a step; saved about 3 seconds after the last change */
    int a=(int)ST[S_ZACC] + wheel_step(), lv=(int)ZLEV(s);
    for(; a>=4; a-=4) if(lv<8) lv++;
    for(; a<=-4; a+=4) if(lv>0) lv--;
    ST[S_ZACC]=(u32)a;
    if((u32)lv!=ZLEV(s)){ s=zoom_set(s,(u32)lv); ST[S_SET]=s; ST[S_ZSAVE]=1; }
    else if(ST[S_ZSAVE] && ++ST[S_ZSAVE]>90u){ ST[S_ZSAVE]=0; settings_save(s); }
  }
  /* the picture: n lines across from c0 on; ZOOM shows the W middle lines of the 160 (off the first) */
  u32 small = mode==M_FIT || mode==M_SMOOTH || mode==M_ZOOM;
  u32 W = mode==M_ZOOM ? 160u-4u*ZLEV(s) : 160u;
  u32 n = mode==M_ZOOM ? (16384u+W/2u)/W : small ? 102u : 128u, c0=(128u-n)/2u;
  if(mode==M_ZOOM) off=(160u-W)/2u;
  u32 bands=BANDS(s), amb = small && bands==3u;
  u32 key = small ? (0x10000u|(n<<4)|bands) : 0u;
  g_cmd1(0x36,MAD_UP);
  if(ST[S_SHOWN]!=key){
    if(small) fill_rows(0,127,band_col[bands]);
    ST[S_SHOWN]=key; ST[S_FRAMES]=0;
  }
  u32 y0 = amb ? 0u : c0, y1 = amb ? 128u : c0+n;
  g_win(2,129,1u+y0,y1);
  te_wait();
  g_ramwr();
  g_width(16);
  push(buf,mode,y0,y1,c0,n,W,off);
  /* battery in a band wide enough, about every 3 seconds (each frame on AMBIENT, which paints the bands anew) */
  if((s & SET_BAT) && c0>=10u){
    u32 fr=ST[S_FRAMES]++;
    if(fr%50u==0u) ST[S_BATMV]=bat_mv();
    if(amb || fr%50u==0u){
      char bt[16]; bat_text(bt, ST[S_BATMV]);
      text_row(128u-c0+(c0-8u)/2u,bt,FG,band_col[bands],4);
    }
  }
}

/* a picture with something in it (1 pixel in 64 looked at) */
static u32 not_black(const u16* buf){
  for(u32 y=4u;y<160u;y+=8u) for(u32 x=4u;x<128u;x+=8u) if(buf[y*128u+x]) return 1u;
  return 0u;
}
/* the frame push of the game (r0 = its 128 x 160 picture, RGB565). After a panel init the backlight comes on with
 * the first picture that is not all black (the game fades in from black), or after about 4 seconds. */
void pdx_present(const u16* buf){
  present(buf);
  g_cmd1(0x36,MADCTL);   /* the game's own direction again, for anything it draws itself */
  if(ST[S_LIGHT] && (not_black(buf) || ++ST[S_LIGHT]>240u)){ ST[S_LIGHT]=0; backlight(); }
}

/* sound: the game's PWM start, timer 7 is the sound; nothing while it is off */
u32 pdx_sound_off(u32 timer){ return timer==7u && (settings() & SET_MUTE); }

/* The panel init of the loader and of the game. The game's comes right after the loader's: then the panel is
 * up already, and no reset and no SLPOUT are needed. */
void pdx_lcd(void){
  __asm__ volatile("cpsid i");
  pdx_wdt();
  u32 pc; __asm__ volatile("mov %0, pc" : "=r"(pc));
  u32 game = pc >= 0x10080000u;   /* the game's XIP window */
  u32 up = game && ST[S_PANEL]==PANEL_UP;
  ST[S_PANEL]=0;
  pads();
  spi_init();
  backlight_off();
  if(!up){
    BB(GPIO0+0x00,4)=1; MS(10); BB(GPIO0+0x00,4)=0; MS(20); BB(GPIO0+0x00,4)=1; MS(150);
    cmd(0x11,0,0); MS(150);
  }
  const u8* p=init_tab;
  while(*p){ u8 c=p[0], n=p[1]; cmd(c,p+2,n); p+=2+n; }
  r_clear_all();
  cmd1(0x36,MADCTL); win_crop();
  cmd(0x29,0,0); MS(20);
  if(game) ST[S_LIGHT]=1u; else ST[S_PANEL]=PANEL_UP;
  ST[S_SHOWN]=0xFFu;
  __asm__ volatile("cpsie i");
}

/* ---- flash app from the rescue block ---- */
#define RESCUE 0x60FF0000u
#define RESCUE_SIZE 0xE000u
void pdx_start_flash(void){
  if(REG(RESCUE+0xE000u)!=0x494E4F53u || REG(RESCUE+0xE004u)!=0x56454458u) return;   /* "SONIXDEV" */
  u32 sp=REG(RESCUE), pc=REG(RESCUE+4u);
  if((sp>>24)!=0x18u || pc>=RESCUE_SIZE) return;
  __asm__ volatile("cpsid i");
  REG(0xE000E010u)=0;
  for(u32 i=0;i<8u;i++){ REG(0xE000E180u+4u*i)=0xFFFFFFFFu; REG(0xE000E280u+4u*i)=0xFFFFFFFFu; }
  for(u32 i=0;i<RESCUE_SIZE;i+=4u) REG(i)=REG(RESCUE+i);
  __asm__ volatile("dsb\n isb");
  REG(0xE000ED08u)=0;
  __asm__ volatile("msr msp, %0\n bx %1" :: "r"(sp), "r"(pc|1u));
  for(;;){}
}
static int c_held(void){ return !(REG(GPIO0+0x00) & (1u<<10)); }
void pdx_start_check(void){
  backlight_off();
  BB(GPIO0+0x04,10)=0; field2(GPIO0+0x08,10,0); field2(GPIO0+0x34,10,1);
  MS(5);
  for(u32 i=0;i<50u;i++){ if(!c_held()) return; MS(20); }
  pdx_start_flash();
}
