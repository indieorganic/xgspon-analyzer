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
#include <time.h>
#include <unistd.h>

#ifdef XGSPON_DPI
#include "svdpi.h"
extern void onu_axil_write(unsigned int address,unsigned int value);
extern void onu_axil_read(unsigned int address,unsigned int *value);
extern void onu_mem_write(unsigned int address,unsigned int value);
extern unsigned int onu_mem_read(unsigned int address);
extern void onu_wait_cycles(unsigned int cycles);
extern void onu_inject_downstream(void);
extern void onu_check_burst(void);
static void dpi_expect(unsigned int got,unsigned int expected,const char *what,int *errors){if(got!=expected){fprintf(stderr,"ONU DPI: %s expected %08x got %08x\n",what,expected,got);(*errors)++;}}
static void dpi_wait_irq(unsigned int mask,int *errors){unsigned int v=0;for(unsigned int i=0;i<10000&&!(v&mask);i++)onu_axil_read(0x14,&v);if(!(v&mask)){fprintf(stderr,"ONU DPI: timeout waiting IRQ %x\n",mask);(*errors)++;}}
int onu_ps_run(int *result){unsigned int v=0;int errors=0;
 onu_axil_read(0,&v);dpi_expect(v,0x5847534e,"ID",&errors);onu_axil_read(0x44,&v);dpi_expect(v,0x12345678,"vendor",&errors);onu_axil_read(0x68,&v);dpi_expect(v,0,"preamble low",&errors);onu_axil_read(0x6c,&v);dpi_expect(v,0xbb521e26,"preamble high",&errors);
 /* Program the same simulation defaults as xgspon-onu. */
 onu_axil_write(0x10,0x0e);onu_axil_write(0x14,0x1f);onu_axil_write(0x40,135432);onu_axil_write(0x44,0x12345678);onu_axil_write(0x48,0x12345678);onu_axil_write(0x4c,(0x3ffu<<16)|0x1001);onu_axil_write(0x50,0x3fff);onu_axil_write(0x54,10800);onu_axil_write(0x58,0);onu_axil_write(0x60,0xfd59bb49);onu_axil_write(0x64,0xc5e51840);onu_axil_write(0x68,0);onu_axil_write(0x6c,0xbb521e26);onu_axil_write(0x70,0);onu_axil_write(0x74,0xa37670c9);onu_axil_write(0x78,0x00004440);
 onu_axil_write(0x30,0x2000);onu_axil_write(0x34,0);onu_axil_write(0x38,32);onu_axil_write(0x40,32);onu_axil_write(8,9);onu_wait_cycles(20);onu_inject_downstream();dpi_wait_irq(4,&errors);for(unsigned int i=0;i<8;i++)dpi_expect(onu_mem_read(0x2000+i*4),0x70000000+i,"downstream DMA word",&errors);onu_axil_write(0x14,4);
 for(unsigned int i=0;i<8;i++) onu_mem_write(0x1000+i*4,0x80000000+i);
 onu_axil_write(0x20,0x1000);onu_axil_write(0x24,0);onu_axil_write(0x28,32);
 onu_axil_write(0x54,0);onu_axil_write(0x58,0);onu_axil_write(0x78,0x00004402);
 onu_axil_write(8,5);dpi_wait_irq(2,&errors);onu_wait_cycles(40);onu_check_burst();
 onu_axil_read(0x14,&v);if(v&8){fprintf(stderr,"ONU DPI: DMA error\n");errors++;}
 *result=errors;return 0;}
#else

#define DEFAULT_REG_BASE UINT64_C(0x80000000)
#define DEFAULT_DMA_BASE UINT64_C(0x60000000)
#define REG_SPAN 0x1000u
#define RX_OFFSET 0x100000u
#define DMA_SPAN 0x200000u
enum { R_ID=0,R_VERSION=4,R_CONTROL=8,R_STATUS=0xc,R_IRQ_ENABLE=0x10,R_IRQ_STATUS=0x14,
 R_TX_ADDR_LO=0x20,R_TX_LENGTH=0x28,R_RX_ADDR_LO=0x30,R_RX_LENGTH=0x38,R_FRAME_BYTES=0x40,
 R_VENDOR_ID=0x44,R_VSSN=0x48,R_ONU_ID_PORT=0x4c,R_ALLOC_PROFILE=0x50,R_RESPONSE=0x54,
 R_EQD=0x58,R_PSYNC_LO=0x60,R_PREAMBLE_LO=0x68,R_DELIMITER_LO=0x70,R_OVERHEAD=0x78 };
enum { ENABLE=1,SOFT_RESET=2,TX_START=4,RX_START=8,ST_ERROR=16,
 IRQ_TX_DONE=2,IRQ_RX_DONE=4,IRQ_ERROR=8 };
struct map { void *raw; size_t len; volatile uint8_t *p; };
struct opt { uint64_t regs,dma;const char *tx,*rx;size_t tx_len,rx_len;unsigned timeout,line;bool init,status; };
static void die(const char *s){perror(s);exit(1);}
static uint64_t num(const char*s){char*e;errno=0;unsigned long long v=strtoull(s,&e,0);if(errno||!*s||*e){fprintf(stderr,"invalid number: %s\n",s);exit(2);}return v;}
static struct map phys(int fd,uint64_t a,size_t n){long p=sysconf(_SC_PAGESIZE);uint64_t b=a&~((uint64_t)p-1);size_t d=a-b,t=d+n;void*v=mmap(NULL,t,PROT_READ|PROT_WRITE,MAP_SHARED,fd,(off_t)b);if(v==MAP_FAILED)die("mmap");return(struct map){v,t,(volatile uint8_t*)v+d};}
static uint32_t rd(volatile uint8_t*r,unsigned o){uint32_t v=*(volatile uint32_t*)(r+o);__sync_synchronize();return v;}
static void wr(volatile uint8_t*r,unsigned o,uint32_t v){*(volatile uint32_t*)(r+o)=v;__sync_synchronize();}
static void wr64(volatile uint8_t*r,unsigned o,uint64_t v){wr(r,o,(uint32_t)v);wr(r,o+4,(uint32_t)(v>>32));}
static uint64_t ms(void){struct timespec t;if(clock_gettime(CLOCK_MONOTONIC,&t))die("clock_gettime");return(uint64_t)t.tv_sec*1000+t.tv_nsec/1000000;}
static void dma_sync(void*p,size_t n){__sync_synchronize();if(msync(p,n,MS_SYNC)&&errno!=EINVAL)die("msync");__sync_synchronize();}
static bool ends(const char*s,const char*x){size_t a=strlen(s),b=strlen(x);return a>=b&&!strcmp(s+a-b,x);}
static size_t hexload(const char*name,unsigned wanted,uint8_t*d,size_t cap){FILE*f=fopen(name,"r");if(!f)die(name);char*l=NULL;size_t z=0,out=0;ssize_t n;unsigned line=0;
 while((n=getline(&l,&z,f))>=0){bool any=false;for(ssize_t i=0;i<n;i++)if(isxdigit((unsigned char)l[i])){any=true;break;}if(!any)continue;if(++line!=wanted)continue;int h=-1;for(ssize_t i=0;i<n;i++)if(isxdigit((unsigned char)l[i])){int c=l[i],v=isdigit(c)?c-'0':tolower(c)-'a'+10;if(h<0)h=v;else{if(out==cap){errno=EFBIG;die("hex input exceeds DMA slot");}d[out++]=(h<<4)|v;h=-1;}}if(h>=0){fprintf(stderr,"odd hex digit count\n");exit(2);}if(out%4){fprintf(stderr,"simulation hex line is not 32-bit-word aligned\n");exit(2);}for(size_t j=0;j<out;j+=4){uint8_t a=d[j],b=d[j+1];d[j]=d[j+3];d[j+1]=d[j+2];d[j+2]=b;d[j+3]=a;}break;}
 free(l);fclose(f);if(line<wanted){fprintf(stderr,"hex line %u not found\n",wanted);exit(2);}return out;}
static size_t load(const char*n,unsigned line,uint8_t*d,size_t cap){if(ends(n,".hex"))return hexload(n,line,d,cap);FILE*f=fopen(n,"rb");if(!f)die(n);size_t z=fread(d,1,cap,f);if(ferror(f))die("fread");if(!feof(f)){fprintf(stderr,"input exceeds DMA slot\n");exit(2);}fclose(f);return z;}
static void save(const char*n,const uint8_t*d,size_t z){FILE*f=fopen(n,"wb");if(!f)die(n);if(fwrite(d,1,z,f)!=z)die("fwrite");if(fclose(f))die("fclose");}
static void display(volatile uint8_t*r){uint32_t s=rd(r,R_STATUS);printf("ID=%08"PRIx32" version=%08"PRIx32" status=%08"PRIx32" irq=%08"PRIx32"\n",rd(r,R_ID),rd(r,R_VERSION),s,rd(r,R_IRQ_STATUS));printf("tx_busy=%u rx_busy=%u tx_done=%u rx_done=%u dma_error=%u ds_locked=%u sfc=%08"PRIx32"\n",!!(s&1),!!(s&2),!!(s&4),!!(s&8),!!(s&16),!!(s&32),rd(r,0x5c));}
static void config(volatile uint8_t*r){wr(r,R_CONTROL,SOFT_RESET);wr(r,R_IRQ_STATUS,0x1f);wr(r,R_IRQ_ENABLE,IRQ_TX_DONE|IRQ_RX_DONE|IRQ_ERROR);
 wr(r,R_FRAME_BYTES,135432);wr(r,R_VENDOR_ID,0x12345678);wr(r,R_VSSN,0x12345678);wr(r,R_ONU_ID_PORT,(0x3ffu<<16)|0x1001);wr(r,R_ALLOC_PROFILE,0x3fff);
 wr(r,R_RESPONSE,10800);wr(r,R_EQD,0);wr(r,R_PSYNC_LO,0xfd59bb49);wr(r,R_PSYNC_LO+4,0xc5e51840);
 wr(r,R_PREAMBLE_LO,0);wr(r,R_PREAMBLE_LO+4,0xbb521e26);wr(r,R_DELIMITER_LO,0);wr(r,R_DELIMITER_LO+4,0xa37670c9);wr(r,R_OVERHEAD,0x00004440);wr(r,R_CONTROL,ENABLE);}
static void waitirq(volatile uint8_t*r,uint32_t wanted,unsigned timeout){uint64_t end=ms()+timeout;for(;;){uint32_t s=rd(r,R_STATUS),q=rd(r,R_IRQ_STATUS);if((s&ST_ERROR)||(q&IRQ_ERROR)){fprintf(stderr,"ONU DMA error: status=%08x irq=%08x\n",s,q);exit(1);}if((q&wanted)==wanted)return;if(ms()>=end){fprintf(stderr,"ONU timeout: wanted=%02x status=%08x irq=%08x\n",wanted,s,q);exit(1);}struct timespec d={0,1000000};nanosleep(&d,NULL);}}
static void usage(const char*p){printf("Usage: %s [--init|--status] [--tx FILE] [--rx-out FILE] [options]\n"
 "  --regs-base N   AXI-Lite physical base (default 0x80000000)\n  --dma-base N    reserved DMA base (default 0x60000000)\n"
 "  --tx-length N   upstream bytes (default: input size)\n  --rx-length N   downstream payload bytes (default 135432)\n"
 "  --hex-line N    simulation hex line (default 1)\n  --timeout-ms N  timeout (default 5000)\n",p);}
int main(int ac,char**av){struct opt o={DEFAULT_REG_BASE,DEFAULT_DMA_BASE,NULL,NULL,0,135432,5000,1,false,false};for(int i=1;i<ac;i++){
#define A(s,f) if(!strcmp(av[i],s)&&i+1<ac){o.f=num(av[++i]);continue;}
 if(!strcmp(av[i],"--tx")&&i+1<ac){o.tx=av[++i];continue;}if(!strcmp(av[i],"--rx-out")&&i+1<ac){o.rx=av[++i];continue;}if(!strcmp(av[i],"--init")){o.init=true;continue;}if(!strcmp(av[i],"--status")){o.status=true;continue;}if(!strcmp(av[i],"--help")){usage(av[0]);return 0;}
 A("--regs-base",regs) A("--dma-base",dma) A("--tx-length",tx_len) A("--rx-length",rx_len) A("--timeout-ms",timeout) A("--hex-line",line) usage(av[0]);return 2;
#undef A
 }
 if(o.regs%4||o.dma%16||o.rx_len>DMA_SPAN-RX_OFFSET){fprintf(stderr,"invalid alignment or DMA length\n");return 2;}int fd=open("/dev/mem",O_RDWR|O_SYNC);if(fd<0)die("open /dev/mem");struct map rm=phys(fd,o.regs,REG_SPAN),dm=phys(fd,o.dma,DMA_SPAN);volatile uint8_t*r=rm.p;uint8_t*d=(uint8_t*)(uintptr_t)dm.p;
 if(rd(r,R_ID)!=0x5847534e){fprintf(stderr,"ONU ID mismatch at 0x%"PRIx64": %08x\n",o.regs,rd(r,R_ID));return 1;}if(o.status){display(r);return 0;}config(r);if(o.init||(!o.tx&&!o.rx)){display(r);return 0;}uint32_t wanted=0;size_t actual=0;
 if(o.tx){actual=load(o.tx,o.line,d,RX_OFFSET);if(!o.tx_len)o.tx_len=actual;if(o.tx_len>actual){fprintf(stderr,"TX length exceeds input\n");return 2;}wr64(r,R_TX_ADDR_LO,o.dma);wr(r,R_TX_LENGTH,o.tx_len);dma_sync(d,o.tx_len);wanted|=IRQ_TX_DONE;}
 if(o.rx){memset(d+RX_OFFSET,0,o.rx_len);wr64(r,R_RX_ADDR_LO,o.dma+RX_OFFSET);wr(r,R_RX_LENGTH,o.rx_len);wr(r,R_FRAME_BYTES,o.rx_len);dma_sync(d+RX_OFFSET,o.rx_len);wanted|=IRQ_RX_DONE;}
 wr(r,R_IRQ_STATUS,0x1f);wr(r,R_CONTROL,ENABLE|(o.rx?RX_START:0)|(o.tx?TX_START:0));waitirq(r,wanted,o.timeout);dma_sync(d,DMA_SPAN);if(o.rx)save(o.rx,d+RX_OFFSET,o.rx_len);display(r);wr(r,R_IRQ_STATUS,wanted|IRQ_ERROR);munmap(rm.raw,rm.len);munmap(dm.raw,dm.len);close(fd);return 0;}
#endif
