#define _GNU_SOURCE
#include "flight_recorder.h"
#include <assert.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

static double seconds(void)
{
    struct timespec t; clock_gettime(CLOCK_MONOTONIC,&t);
    return t.tv_sec+t.tv_nsec/1e9;
}

int main(void)
{
    FlightRecorder r;
    char directory[]="/tmp/drone-recorder-test-XXXXXX",path[512],backup[520],line[1000];
    struct stat st;
    FILE *file;
    int n, lines=0;
    double started;
    assert(mkdtemp(directory));
    snprintf(path,sizeof(path),"%s/log",directory);
    snprintf(backup,sizeof(backup),"%s.1",path);
    assert(flight_recorder_start(&r,path)==0);
    memset(line,'x',sizeof(line)); line[sizeof(line)-2]='\n';line[sizeof(line)-1]=0;
    /* A paused writer must never stall a control-loop submit. */
    assert(kill(r.pid,SIGSTOP)==0);
    usleep(10000);
    started=seconds();
    for(n=0;n<20000;++n)flight_recorder_submit(&r,line);
    assert(seconds()-started<1.0);
    assert(r.dropped>0);
    assert(kill(r.pid,SIGCONT)==0);
    flight_recorder_stop(&r);
    unlink(path);unlink(backup);
    /* Rotation is bounded and never splits a record. Drain each successful
     * send; retry only in this offline test, never in flight. */
    assert(flight_recorder_start(&r,path)==0);
    for(n=0;n<500;++n) {
        unsigned before=r.submitted;
        double deadline=seconds()+5;
        do {
            flight_recorder_submit(&r,line);
            if(r.submitted==before)usleep(1000);
            assert(seconds()<deadline);
        } while(r.submitted==before);
    }
    usleep(100000);
    flight_recorder_stop(&r);
    assert(stat(path,&st)==0 && st.st_size<=FLIGHT_LOG_BYTES);
    assert(stat(backup,&st)==0 && st.st_size<=FLIGHT_LOG_BYTES);
    file=fopen(path,"r");assert(file);
    while(fgets(line,sizeof(line),file)) {assert(strlen(line)==998+1 && line[998]=='\n');++lines;}
    fclose(file);assert(lines>0);
    /* Existing evidence survives a fresh process opening the same file. */
    assert(stat(path,&st)==0);
    {
        off_t size=st.st_size;
        assert(flight_recorder_start(&r,path)==0);
        flight_recorder_submit(&r,"{\"restart\":1}\n");
        flight_recorder_stop(&r);
        assert(stat(path,&st)==0 && st.st_size>size);
    }
    /* Storage errors disable diagnostics, without terminating the caller. */
    assert(flight_recorder_start(&r,"/dev/full")==0);
    flight_recorder_submit(&r,"{}\n");
    for(n=0;n<100 && r.fd>=0;++n) {usleep(10000);flight_recorder_check(&r);}
    assert(r.fd<0);
    flight_recorder_submit(&r,"{}\n");assert(r.dropped>0);
    flight_recorder_stop(&r);
    /* The tmpfs trace has an independent cap; its worker must not enlarge
     * the persistent log. Exercise a smaller bound for deterministic rotation. */
    unlink(path);unlink(backup);
    assert(flight_recorder_start_bounded(&r,path,2*FLIGHT_RECORD_BYTES)==0);
    for(n=0;n<50;++n) {
        flight_recorder_submit(&r,"{\"event\":\"bounded-trace\",\"sample\":1234567890}\n");
        usleep(1000);
    }
    flight_recorder_stop(&r);
    assert(stat(path,&st)==0 && st.st_size<=2*FLIGHT_RECORD_BYTES);
    /* Fill beyond the cap without any control-thread waits. */
    assert(flight_recorder_start_bounded(&r,path,2*FLIGHT_RECORD_BYTES)==0);
    for(n=0;n<50;++n) {
        flight_recorder_submit(&r,"{\"event\":\"bounded-trace\",\"sample\":1234567890}\n");
        usleep(1000);
    }
    flight_recorder_stop(&r);
    assert(stat(path,&st)==0 && st.st_size<=2*FLIGHT_RECORD_BYTES);
    assert(stat(backup,&st)==0 && st.st_size<=2*FLIGHT_RECORD_BYTES);
    unlink(path);unlink(backup);rmdir(directory);
    puts("Flight recorder PASS: nonblocking full queue, bounded whole-record rotation, restart append, disk failure isolation");
    return 0;
}
