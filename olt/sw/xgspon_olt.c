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
extern void olt_axil_write(unsigned int address,unsigned int value);
extern void olt_axil_read(unsigned int address,unsigned int *value);
extern void olt_mem_write(unsigned int address,unsigned int value);
extern unsigned int olt_mem_read(unsigned int address);
extern void olt_wait_cycles(unsigned int cycles);
extern void olt_check_frame(void);

static void dpi_expect(unsigned int got,unsigned int expected,const char *what,int *errors) {
  if(got!=expected){fprintf(stderr,"OLT DPI: %s expected %08x got %08x\n",what,expected,got);(*errors)++;}
}
static void dpi_wait_irq(unsigned int mask,int *errors) {
  unsigned int value=0;
  for(unsigned int i=0;i<10000 && !(value&mask);i++) olt_axil_read(0x14,&value);
  if(!(value&mask)){fprintf(stderr,"OLT DPI: timeout waiting for IRQ %x\n",mask);(*errors)++;}
}
int olt_ps_run(int *result) {
  unsigned int value=0; int errors=0;
  olt_axil_read(0,&value); dpi_expect(value,0x5847534f,"ID",&errors);
  olt_axil_read(0x28,&value); dpi_expect(value,135432,"default TX length",&errors);
  olt_axil_read(0x44,&value); dpi_expect(value,0xfd59bb49,"PSync low",&errors);
  olt_axil_read(0x84,&value); dpi_expect(value,0xa37670c9,"delimiter high",&errors);

  /* Same simulation defaults and descriptor sequence used by xgspon-olt. */
  olt_axil_write(0x10,0x0e); olt_axil_write(0x14,0x1f);
  olt_axil_write(0x40,135432); olt_axil_write(0x44,0xfd59bb49); olt_axil_write(0x48,0xc5e51840);
  olt_axil_write(0x4c,0x0001ff0c); olt_axil_write(0x50,0x12345678);
  olt_axil_write(0x54,0); olt_axil_write(0x58,0); olt_axil_write(0x5c,0x00c80020);
  for(unsigned int i=0;i<4;i++){unsigned int b=0x80+i*0x10;olt_axil_write(b,0);olt_axil_write(b+4,0xa37670c9);olt_axil_write(b+8,4|(i?0x100:0));}

  olt_axil_write(0x30,0x2000); olt_axil_write(0x34,0); olt_axil_write(0x38,32);
  olt_axil_write(8,9); dpi_wait_irq(4,&errors);
  for(unsigned int i=0;i<8;i++) dpi_expect(olt_mem_read(0x2000+i*4),0x90000000+i,"upstream DMA word",&errors);
  olt_axil_write(0x14,4);

  for(unsigned int i=0;i<8;i++) olt_mem_write(0x1000+i*4,0x10000000+i);
  olt_axil_write(0x20,0x1000); olt_axil_write(0x24,0); olt_axil_write(0x28,32);
  olt_axil_write(8,5); dpi_wait_irq(2,&errors); olt_wait_cycles(30); olt_check_frame();
  olt_axil_read(0x14,&value); if(value&8){fprintf(stderr,"OLT DPI: unexpected DMA error\n");errors++;}
  *result=errors;
  return 0;
}
#else

#define DEFAULT_REG_BASE  UINT64_C(0x80000000)
#define DEFAULT_DMA_BASE  UINT64_C(0x60000000)
#define REG_SPAN          UINT64_C(0x1000)
#define RX_OFFSET         UINT64_C(0x100000)
#define DMA_SPAN          UINT64_C(0x200000)

enum { R_ID=0x000, R_VERSION=0x004, R_CONTROL=0x008, R_STATUS=0x00c,
       R_IRQ_ENABLE=0x010, R_IRQ_STATUS=0x014, R_TX_ADDR_LO=0x020,
       R_TX_ADDR_HI=0x024, R_TX_LENGTH=0x028, R_RX_ADDR_LO=0x030,
       R_RX_ADDR_HI=0x034, R_RX_LENGTH=0x038, R_FRAME_BYTES=0x040,
       R_PSYNC_LO=0x044, R_PSYNC_HI=0x048, R_OC_PIT_TOL=0x04c,
       R_OC_PON_ID=0x050, R_SFC_LO=0x054, R_SFC_HI=0x058,
       R_GRANT_TEQD=0x05c, R_PROFILE0=0x080 };
enum { CTRL_ENABLE=1, CTRL_SOFT_RESET=2, CTRL_TX_START=4, CTRL_RX_START=8,
       ST_TX_BUSY=1, ST_RX_BUSY=2, ST_TX_DONE=4, ST_RX_DONE=8,
       ST_DMA_ERROR=16, IRQ_TX_DONE=2, IRQ_RX_DONE=4, IRQ_DMA_ERROR=8 };

struct mapping { void *raw; size_t raw_len; volatile uint8_t *ptr; };
struct options {
  uint64_t regs_base, dma_base;
  const char *tx_file, *rx_file;
  size_t tx_len, rx_len;
  unsigned timeout_ms, hex_line;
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
static bool suffix(const char *s,const char *x) {
  size_t a=strlen(s),b=strlen(x); return a>=b && !strcmp(s+a-b,x);
}
static size_t load_hex_line(const char *name,unsigned wanted,uint8_t *dst,size_t cap) {
  FILE *f=fopen(name,"r"); if(!f) die(name); char *line=NULL; size_t alloc=0; ssize_t n;
  unsigned current=0; size_t out=0;
  while((n=getline(&line,&alloc,f))>=0) {
    bool content=false; for(ssize_t i=0;i<n;i++) if(isxdigit((unsigned char)line[i])) { content=true; break; }
    if(!content) continue;
    current++;
    if(current!=wanted) continue;
    int high=-1;
    for(ssize_t i=0;i<n;i++) if(isxdigit((unsigned char)line[i])) {
      int c=line[i],v=isdigit(c)?c-'0':tolower(c)-'a'+10;
      if(high<0) high=v; else { if(out==cap){errno=EFBIG;die("hex input exceeds DMA slot");} dst[out++]=(uint8_t)((high<<4)|v); high=-1; }
    }
    if(high>=0){fprintf(stderr,"odd number of hex digits\n");exit(2);}
    if(out%4){fprintf(stderr,"simulation hex line is not a whole number of 32-bit words\n");exit(2);}
    for(size_t j=0;j<out;j+=4){uint8_t a=dst[j],b=dst[j+1];dst[j]=dst[j+3];dst[j+1]=dst[j+2];dst[j+2]=b;dst[j+3]=a;}
    break;
  }
  free(line); fclose(f);
  if(current<wanted){fprintf(stderr,"hex line %u not found in %s\n",wanted,name);exit(2);} return out;
}
static size_t load_input(const char *name,unsigned line,uint8_t *dst,size_t cap) {
  if(suffix(name,".hex")) return load_hex_line(name,line,dst,cap);
  FILE *f=fopen(name,"rb"); if(!f) die(name); size_t n=fread(dst,1,cap,f);
  if(ferror(f)) die("fread");
  if(!feof(f)){fprintf(stderr,"input exceeds DMA slot\n");exit(2);}
  fclose(f); return n;
}
static void save_output(const char *name,const uint8_t *p,size_t n) {
  FILE *f=fopen(name,"wb"); if(!f) die(name);
  if(fwrite(p,1,n,f)!=n) die("fwrite");
  if(fclose(f)) die("fclose");
}
static void show_status(volatile uint8_t *r) {
  uint32_t s=rd(r,R_STATUS),q=rd(r,R_IRQ_STATUS);
  printf("ID=%08"PRIx32" version=%08"PRIx32" status=%08"PRIx32" irq=%08"PRIx32"\n",rd(r,R_ID),rd(r,R_VERSION),s,q);
  printf("tx_busy=%u rx_busy=%u tx_done=%u rx_done=%u dma_error=%u rx_locked=%u\n",
    !!(s&1),!!(s&2),!!(s&4),!!(s&8),!!(s&16),!!(s&128));
}
static void configure(volatile uint8_t *r) {
  wr(r,R_CONTROL,CTRL_SOFT_RESET); wr(r,R_IRQ_STATUS,0x1f);
  wr(r,R_IRQ_ENABLE,IRQ_TX_DONE|IRQ_RX_DONE|IRQ_DMA_ERROR);
  wr(r,R_FRAME_BYTES,135432); wr(r,R_PSYNC_LO,0xfd59bb49); wr(r,R_PSYNC_HI,0xc5e51840);
  wr(r,R_OC_PIT_TOL,0x0001ff0c); wr(r,R_OC_PON_ID,0x12345678);
  wr(r,R_SFC_LO,0); wr(r,R_SFC_HI,0); wr(r,R_GRANT_TEQD,0x00c80020);
  for(unsigned i=0;i<4;i++){unsigned b=R_PROFILE0+i*0x10;wr(r,b,0);wr(r,b+4,0xa37670c9);wr(r,b+8,4|(i?0x100:0));}
  wr(r,R_CONTROL,CTRL_ENABLE);
}
static void wait_events(volatile uint8_t *r,uint32_t wanted,unsigned timeout) {
  uint64_t end=now_ms()+timeout;
  for(;;){uint32_t s=rd(r,R_STATUS),q=rd(r,R_IRQ_STATUS);
    if((s&ST_DMA_ERROR)||(q&IRQ_DMA_ERROR)){fprintf(stderr,"OLT DMA error: status=%08x irq=%08x\n",s,q);exit(1);}
    if((q&wanted)==wanted) return;
    if(now_ms()>=end){fprintf(stderr,"OLT timeout: wanted IRQ %02x, status=%08x irq=%08x\n",wanted,s,q);exit(1);}
    struct timespec d={0,1000000}; nanosleep(&d,NULL);
  }
}
static void usage(const char *p) {
  printf("Usage: %s [--init|--status] [--tx FILE] [--rx-out FILE] [options]\n"
    "  --regs-base N   AXI-Lite physical base (default 0x80000000)\n"
    "  --dma-base N    reserved DMA physical base (default 0x60000000)\n"
    "  --tx-length N   transmit bytes (default: input size)\n"
    "  --rx-length N   receive bytes (default 520)\n"
    "  --hex-line N    line selected from simulation .hex input (default 1)\n"
    "  --timeout-ms N  completion timeout (default 5000)\n",p);
}
int main(int argc,char **argv) {
  struct options o={DEFAULT_REG_BASE,DEFAULT_DMA_BASE,NULL,NULL,0,520,5000,1,false,false};
  for(int i=1;i<argc;i++){
#define ARG(name,field) if(!strcmp(argv[i],name)&&i+1<argc){o.field=number(argv[++i]);continue;}
    if(!strcmp(argv[i],"--tx")&&i+1<argc){o.tx_file=argv[++i];continue;}
    if(!strcmp(argv[i],"--rx-out")&&i+1<argc){o.rx_file=argv[++i];continue;}
    if(!strcmp(argv[i],"--init")){o.init_only=true;continue;} if(!strcmp(argv[i],"--status")){o.status_only=true;continue;}
    if(!strcmp(argv[i],"--help")){usage(argv[0]);return 0;}
    ARG("--regs-base",regs_base) ARG("--dma-base",dma_base) ARG("--tx-length",tx_len)
    ARG("--rx-length",rx_len) ARG("--timeout-ms",timeout_ms) ARG("--hex-line",hex_line)
    usage(argv[0]); return 2;
#undef ARG
  }
  if(o.regs_base%4 || o.dma_base%16 || o.rx_len>DMA_SPAN-RX_OFFSET){fprintf(stderr,"invalid alignment or DMA length\n");return 2;}
  int fd=open("/dev/mem",O_RDWR|O_SYNC); if(fd<0) die("open /dev/mem");
  struct mapping rm=map_phys(fd,o.regs_base,REG_SPAN),dm=map_phys(fd,o.dma_base,DMA_SPAN);
  volatile uint8_t *r=rm.ptr; uint8_t *dma=(uint8_t *)(uintptr_t)dm.ptr;
  if(rd(r,R_ID)!=0x5847534f){fprintf(stderr,"OLT ID mismatch at 0x%"PRIx64": %08x\n",o.regs_base,rd(r,R_ID));return 1;}
  if(o.status_only){show_status(r);return 0;} configure(r); if(o.init_only||(!o.tx_file&&!o.rx_file)){show_status(r);return 0;}
  uint32_t wanted=0; size_t tx_actual=0;
  if(o.tx_file){tx_actual=load_input(o.tx_file,o.hex_line,dma,RX_OFFSET);if(!o.tx_len)o.tx_len=tx_actual;if(o.tx_len>tx_actual){fprintf(stderr,"TX length exceeds input\n");return 2;}wr64(r,R_TX_ADDR_LO,o.dma_base);wr(r,R_TX_LENGTH,o.tx_len);wr(r,R_FRAME_BYTES,o.tx_len);sync_dma(dma,o.tx_len);wanted|=IRQ_TX_DONE;}
  if(o.rx_file){memset(dma+RX_OFFSET,0,o.rx_len);wr64(r,R_RX_ADDR_LO,o.dma_base+RX_OFFSET);wr(r,R_RX_LENGTH,o.rx_len);sync_dma(dma+RX_OFFSET,o.rx_len);wanted|=IRQ_RX_DONE;}
  wr(r,R_IRQ_STATUS,0x1f); uint32_t control=CTRL_ENABLE|(o.rx_file?CTRL_RX_START:0)|(o.tx_file?CTRL_TX_START:0);wr(r,R_CONTROL,control);
  wait_events(r,wanted,o.timeout_ms); sync_dma(dma,DMA_SPAN); if(o.rx_file)save_output(o.rx_file,dma+RX_OFFSET,o.rx_len);
  show_status(r); wr(r,R_IRQ_STATUS,wanted|IRQ_DMA_ERROR); munmap(rm.raw,rm.raw_len);munmap(dm.raw,dm.raw_len);close(fd);return 0;
}
#endif
