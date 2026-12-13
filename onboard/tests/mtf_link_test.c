#define _GNU_SOURCE
#include "mtf_link.h"
#include <assert.h>
#include <fcntl.h>
#include <stdlib.h>
#include <stdio.h>
#include <unistd.h>
#include <time.h>

int main(void)
{
    const unsigned char flow[]={0x24,0x58,0x3c,0,2,0x1f,9,0,0x43,0,0,0,0,0,0,0,0,0x70};
    const unsigned char range[]={0x24,0x58,0x3c,0,1,0x1f,5,0,0xff,0x14,0,0,0,0xff};
    int master=posix_openpt(O_RDWR|O_NOCTTY);
    assert(master>=0 && !grantpt(master) && !unlockpt(master));
    MtfLink link;Mtf02 copy;
    assert(!mtf_link_start(&link,ptsname(master),10.5f));
    /* Consumer intentionally does not read for 400ms; the reader must still
     * timestamp each 20ms packet independently, not batch them on readback. */
    for(unsigned i=0;i<20;++i) {
        assert(write(master,range,sizeof(range))==(ssize_t)sizeof(range));
        assert(write(master,flow,sizeof(flow))==(ssize_t)sizeof(flow));
        usleep(20000);
    }
    mtf_link_read(&link,&copy);
    assert(copy.flow_frames==20 && copy.range_frames==20 && !copy.checksum_errors);
    assert(copy.sample.flow_delta_ms>=10 && copy.sample.flow_delta_ms<=40);
    Mtf02Sample sample;
    assert(!mtf02_read(&copy,copy.last_flow_received_ms,100,&sample));
    assert(mtf02_read(&copy,copy.last_flow_received_ms+101,100,&sample));
    mtf_link_stop(&link);assert(!link.started && link.sensor.fd<0);
    close(master);
    puts("MTF UART thread: independent capture, intervals, freshness and clean join PASS");
    return 0;
}
