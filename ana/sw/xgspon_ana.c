#define _POSIX_C_SOURCE 200809L
#define _FILE_OFFSET_BITS 64
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#ifdef XGSPON_DPI
#include "svdpi.h"
extern void ana_axil_write(unsigned int address,unsigned int value);
extern void ana_axil_read(unsigned int address,unsigned int *value);
extern void ana_wait_status(unsigned int mask);
extern void ana_stim_go(void);
extern void ana_check_ds(void);
extern void ana_check_us(void);

static void dpi_expect(unsigned int got,unsigned int expected,const char *what,int *errors) {
  if(got!=expected){fprintf(stderr,"ANA DPI: %s expected %08x got %08x\n",what,expected,got);(*errors)++;}
}
int ana_ps_run(int *result) {
  unsigned int value=0; int errors=0;
  ana_axil_read(0x000,&value); dpi_expect(value,0x58475341,"ID",&errors);
  ana_axil_read(0x004,&value); dpi_expect(value,0x00010000,"VERSION",&errors);
  ana_axil_read(0x040,&value); dpi_expect(value,135432,"DS_FRAME_BYTES default",&errors);
  ana_axil_read(0x044,&value); dpi_expect(value,0xfd59bb49,"PSYNC low default",&errors);
  fprintf(stderr,"ANA DPI: defaults checked, errors=%d\n",errors);

  /* Same simulation defaults/descriptor sequence used by xgspon-ana. */
  ana_axil_write(0x10,0x03); ana_axil_write(0x14,0x1ff); /* irq enable ds_done|us_done, clear status */
  ana_axil_write(0x020,0x00010000); ana_axil_write(0x024,0); ana_axil_write(0x028,432); /* DS capture buffer */
  ana_axil_write(0x030,0x00020000); ana_axil_write(0x034,0); ana_axil_write(0x038,288); /* US capture buffer */
  /* GRANT_TEQD.default_grant_size: feeds the US bit-aligner's manual arm
   * fallback (xgspon_ana_top.sv's us_manual_arm) a real expected grant size
   * for this test's one real burst (4 GrantSize units = 16 payload words).
   * Left at the register's reset default (32) this fed the bit-aligner a
   * search window 8x too wide, so it consumed real payload plus 48 extra
   * words of descrambled idle before hitting the capture's fixed capacity --
   * found empirically as non-zero padding in the checked record. */
  ana_axil_write(0x054,0x00c80004);
  ana_axil_write(0x008,0x0d); /* enable | ds_rx_start | us_rx_start */
  fprintf(stderr,"ANA DPI: DMA armed, starting stimulus\n");

  ana_stim_go(); /* release the testbench's DS/US GTH stimulus injectors */

  fprintf(stderr,"ANA DPI: waiting for DS done\n");
  ana_wait_status(0x1); /* IRQ_STATUS.ds_done (sticky, bit0) */
  fprintf(stderr,"ANA DPI: DS done, checking record\n");
  ana_check_ds();
  fprintf(stderr,"ANA DPI: waiting for US done\n");
  ana_wait_status(0x2); /* IRQ_STATUS.us_done (sticky, bit1) */
  fprintf(stderr,"ANA DPI: US done, checking record\n");
  ana_check_us();

  ana_axil_read(0x00c,&value);
  if (value & 0x180) { fprintf(stderr,"ANA DPI: unexpected DMA error, status=%08x\n",value); errors++; }

  *result=errors;
  return 0;
}
#else

#define DEFAULT_REG_BASE  UINT64_C(0x80000000)
#define DEFAULT_DMA_BASE  UINT64_C(0x60000000)
#define REG_SPAN          UINT64_C(0x1000)
#define US_OFFSET         UINT64_C(0x100000)
#define DMA_SPAN          UINT64_C(0x200000)

enum { R_ID=0x000, R_VERSION=0x004, R_CONTROL=0x008, R_STATUS=0x00c,
       R_IRQ_ENABLE=0x010, R_IRQ_STATUS=0x014,
       R_DS_RX_ADDR_LO=0x020, R_DS_RX_ADDR_HI=0x024, R_DS_RX_LENGTH=0x028,
       R_US_RX_ADDR_LO=0x030, R_US_RX_ADDR_HI=0x034, R_US_RX_LENGTH=0x038,
       R_DS_FRAME_BYTES=0x040, R_PSYNC_LO=0x044, R_PSYNC_HI=0x048,
       R_OC_PIT_TOL=0x04c, R_OC_PON_ID=0x050, R_GRANT_TEQD=0x054,
       R_PROFILE0=0x080,
       R_DS_SFC_LO=0x0e0, R_DS_SFC_HI=0x0e4, R_DS_CAPTURE_COUNT=0x0e8, R_US_CAPTURE_COUNT=0x0ec };
enum { CTRL_ENABLE=1, CTRL_SOFT_RESET=2, CTRL_DS_RX_START=4, CTRL_US_RX_START=8,
       ST_DS_BUSY=1, ST_US_BUSY=2, ST_DS_DONE=4, ST_US_DONE=8, ST_DMA_ERROR=16,
       IRQ_DS_DONE=1, IRQ_US_DONE=2, IRQ_DMA_ERROR=4 };

struct mapping { void *raw; size_t raw_len; volatile uint8_t *ptr; };
struct options {
  uint64_t regs_base, dma_base;
  const char *ds_out, *us_out;
  size_t ds_len, us_len;
  unsigned timeout_ms;
  bool init_only, status_only;
};

static void die(const char *s) { perror(s); exit(EXIT_FAILURE); }
static uint64_t number(const char *s) {
  char *end; errno=0; unsigned long long v=strtoull(s,&end,0);
  if(errno || *s=='\0' || *end!='\0') { fprintf(stderr,"invalid number: %s\n",s); exit(2); }
  return (uint64_t)v;
}
static struct mapping map_phys(int fd,uint64_t base,size_t len) {
  long p=sysconf(_SC_PAGESIZE); uint64_t aligned=base&~((uint64_t)p-1);
  size_t delta=(size_t)(base-aligned), total=delta+len;
  void *v=mmap(NULL,total,PROT_READ|PROT_WRITE,MAP_SHARED,fd,(off_t)aligned);
  if(v==MAP_FAILED) die("mmap");
  return (struct mapping){v,total,(volatile uint8_t *)v+delta};
}
static uint32_t rd(volatile uint8_t *r,unsigned o) {
  uint32_t v=*(volatile uint32_t *)(r+o); __sync_synchronize(); return v;
}
static void wr(volatile uint8_t *r,unsigned o,uint32_t v) {
  *(volatile uint32_t *)(r+o)=v; __sync_synchronize();
}
static void wr64(volatile uint8_t *r,unsigned lo,uint64_t v) {
  wr(r,lo,(uint32_t)v); wr(r,lo+4,(uint32_t)(v>>32));
}
static uint64_t now_ms(void) {
  struct timespec t; if(clock_gettime(CLOCK_MONOTONIC,&t)) die("clock_gettime");
  return (uint64_t)t.tv_sec*1000+(uint64_t)t.tv_nsec/1000000;
}
static void sync_dma(void *p,size_t n) {
  __sync_synchronize();
  if(msync(p,n,MS_SYNC) && errno!=EINVAL) die("msync");
  __sync_synchronize();
}
static void save_output(const char *name,const uint8_t *p,size_t n) {
  FILE *f=fopen(name,"wb"); if(!f) die(name);
  if(fwrite(p,1,n,f)!=n) die("fwrite");
  if(fclose(f)) die("fclose");
}
static void show_status(volatile uint8_t *r) {
  uint32_t s=rd(r,R_STATUS),q=rd(r,R_IRQ_STATUS);
  printf("ID=%08"PRIx32" version=%08"PRIx32" status=%08"PRIx32" irq=%08"PRIx32"\n",rd(r,R_ID),rd(r,R_VERSION),s,q);
  printf("ds_busy=%u us_busy=%u ds_done=%u us_done=%u dma_error=%u ds_locked=%u us_locked=%u\n",
    !!(s&1),!!(s&2),!!(s&4),!!(s&8),!!(s&0x180),!!(s&0x20),!!(s&0x40));
  printf("ds_capture_count=%u us_capture_count=%u\n", rd(r,R_DS_CAPTURE_COUNT), rd(r,R_US_CAPTURE_COUNT));
}
static void configure(volatile uint8_t *r) {
  wr(r,R_CONTROL,CTRL_SOFT_RESET); wr(r,R_IRQ_STATUS,0x1ff);
  wr(r,R_IRQ_ENABLE,IRQ_DS_DONE|IRQ_US_DONE|IRQ_DMA_ERROR);
  wr(r,R_DS_FRAME_BYTES,135432); wr(r,R_PSYNC_LO,0xfd59bb49); wr(r,R_PSYNC_HI,0xc5e51840);
  wr(r,R_OC_PIT_TOL,0x0001ff0c); wr(r,R_OC_PON_ID,0x12345678); wr(r,R_GRANT_TEQD,0x00c80020);
  for(unsigned i=0;i<4;i++){unsigned b=R_PROFILE0+i*0x10;wr(r,b,0);wr(r,b+4,0xa37670c9);wr(r,b+8,4|(i?0x100:0));}
  wr(r,R_CONTROL,CTRL_ENABLE);
}
static void wait_events(volatile uint8_t *r,uint32_t wanted,unsigned timeout) {
  uint64_t end=now_ms()+timeout;
  for(;;){uint32_t s=rd(r,R_STATUS),q=rd(r,R_IRQ_STATUS);
    if(s&ST_DMA_ERROR){fprintf(stderr,"ANA DMA error: status=%08x irq=%08x\n",s,q);exit(1);}
    if((q&wanted)==wanted) return;
    if(now_ms()>=end){fprintf(stderr,"ANA timeout: wanted IRQ %02x, status=%08x irq=%08x\n",wanted,s,q);exit(1);}
    struct timespec d={0,1000000}; nanosleep(&d,NULL);
  }
}
static void usage(const char *p) {
  printf("Usage: %s [--init|--status] [--ds-out FILE] [--us-out FILE] [options]\n"
    "  --regs-base N   AXI-Lite physical base (default 0x80000000)\n"
    "  --dma-base N    reserved DMA physical base (default 0x60000000)\n"
    "  --ds-length N   downstream capture bytes (default 432, one record)\n"
    "  --us-length N   upstream capture bytes (default 288, one record)\n"
    "  --timeout-ms N  completion timeout (default 5000)\n",p);
}
int main(int argc,char **argv) {
  struct options o={DEFAULT_REG_BASE,DEFAULT_DMA_BASE,NULL,NULL,432,288,5000,false,false};
  for(int i=1;i<argc;i++){
#define ARG(name,field) if(!strcmp(argv[i],name)&&i+1<argc){o.field=number(argv[++i]);continue;}
    if(!strcmp(argv[i],"--ds-out")&&i+1<argc){o.ds_out=argv[++i];continue;}
    if(!strcmp(argv[i],"--us-out")&&i+1<argc){o.us_out=argv[++i];continue;}
    if(!strcmp(argv[i],"--init")){o.init_only=true;continue;} if(!strcmp(argv[i],"--status")){o.status_only=true;continue;}
    if(!strcmp(argv[i],"--help")){usage(argv[0]);return 0;}
    ARG("--regs-base",regs_base) ARG("--dma-base",dma_base) ARG("--ds-length",ds_len)
    ARG("--us-length",us_len) ARG("--timeout-ms",timeout_ms)
    usage(argv[0]); return 2;
#undef ARG
  }
  if(o.regs_base%4 || o.dma_base%16 || o.us_len>DMA_SPAN-US_OFFSET){fprintf(stderr,"invalid alignment or DMA length\n");return 2;}
  int fd=open("/dev/mem",O_RDWR|O_SYNC); if(fd<0) die("open /dev/mem");
  struct mapping rm=map_phys(fd,o.regs_base,REG_SPAN),dm=map_phys(fd,o.dma_base,DMA_SPAN);
  volatile uint8_t *r=rm.ptr; uint8_t *dma=(uint8_t *)(uintptr_t)dm.ptr;
  if(rd(r,R_ID)!=0x58475341){fprintf(stderr,"ANA ID mismatch at 0x%"PRIx64": %08x\n",o.regs_base,rd(r,R_ID));return 1;}
  if(o.status_only){show_status(r);return 0;} configure(r); if(o.init_only||(!o.ds_out&&!o.us_out)){show_status(r);return 0;}
  uint32_t wanted=0;
  if(o.ds_out){memset(dma,0,o.ds_len);wr64(r,R_DS_RX_ADDR_LO,o.dma_base);wr(r,R_DS_RX_LENGTH,o.ds_len);sync_dma(dma,o.ds_len);wanted|=IRQ_DS_DONE;}
  if(o.us_out){memset(dma+US_OFFSET,0,o.us_len);wr64(r,R_US_RX_ADDR_LO,o.dma_base+US_OFFSET);wr(r,R_US_RX_LENGTH,o.us_len);sync_dma(dma+US_OFFSET,o.us_len);wanted|=IRQ_US_DONE;}
  wr(r,R_IRQ_STATUS,0x1ff); uint32_t control=CTRL_ENABLE|(o.ds_out?CTRL_DS_RX_START:0)|(o.us_out?CTRL_US_RX_START:0);wr(r,R_CONTROL,control);
  wait_events(r,wanted,o.timeout_ms); sync_dma(dma,DMA_SPAN);
  if(o.ds_out) save_output(o.ds_out,dma,o.ds_len);
  if(o.us_out) save_output(o.us_out,dma+US_OFFSET,o.us_len);
  show_status(r); wr(r,R_IRQ_STATUS,wanted|IRQ_DMA_ERROR); munmap(rm.raw,rm.raw_len);munmap(dm.raw,dm.raw_len);close(fd);return 0;
}
#endif
