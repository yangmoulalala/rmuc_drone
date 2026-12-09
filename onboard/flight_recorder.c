#define _GNU_SOURCE
#include "flight_recorder.h"
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#ifdef FLIGHT_RECORDER_WORKER
static volatile sig_atomic_t recording = 1;
static void stop_recording(int sig) { (void)sig; recording = 0; }
static unsigned long long clock_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (unsigned long long)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

static int write_all(int fd, const char *data, size_t n)
{
    while (n) {
        ssize_t w = write(fd, data, n);
        if (w < 0 && errno == EINTR) continue;
        if (w <= 0) return -1;
        data += w; n -= (size_t)w;
    }
    return 0;
}

static void record_loop(int socket_fd, int file_fd, const char *path, pid_t parent, size_t limit)
{
    char line[FLIGHT_RECORD_BYTES], backup[512];
    struct stat st;
    size_t bytes;
    unsigned long long synced = clock_ms();
    int dirty = 0, failed = 0;
    signal(SIGINT, stop_recording);
    signal(SIGTERM, stop_recording);
    signal(SIGHUP, stop_recording);
    prctl(PR_SET_NAME, "drone-recorder");
    /* A killed runtime must not leave a recorder waiting forever. */
    prctl(PR_SET_PDEATHSIG, SIGTERM);
    if (getppid() != parent) recording = 0;
    if (fstat(file_fd, &st)) _exit(1);
    bytes = (size_t)st.st_size;
    snprintf(backup, sizeof(backup), "%s.1", path);
    while (recording) {
        struct pollfd p = {socket_fd, POLLIN, 0};
        int ready = poll(&p, 1, 200);
        if (ready < 0 && errno != EINTR) { failed = 1; break; }
        if (ready > 0 && (p.revents & POLLIN)) {
            ssize_t n = recv(socket_fd, line, sizeof(line), 0);
            if (!n) break;
            if (n < 0) { if (errno == EINTR) continue; failed = 1; break; }
            if (bytes + (size_t)n > limit) {
                if (fsync(file_fd)) { failed = 1; break; }
                close(file_fd); file_fd = -1;
                if (rename(path, backup)) { failed = 1; break; }
                file_fd = open(path, O_CREAT | O_TRUNC | O_WRONLY, 0644);
                if (file_fd < 0) { failed = 1; break; }
                bytes = 0;
                /* Commit the new directory entries as well as file contents. */
                {
                    char directory[512]; char *slash; int dir_fd;
                    snprintf(directory, sizeof(directory), "%s", path);
                    slash = strrchr(directory, '/');
                    if (slash) { *slash = 0; dir_fd = open(*directory ? directory : "/", O_RDONLY | O_DIRECTORY); }
                    else dir_fd = open(".", O_RDONLY | O_DIRECTORY);
                    if (dir_fd < 0 || fsync(dir_fd)) failed = 1;
                    if (dir_fd >= 0) close(dir_fd);
                    if (failed) break;
                }
            }
            if (write_all(file_fd, line, (size_t)n)) { failed = 1; break; }
            bytes += (size_t)n; dirty = 1;
        }
        if (dirty && clock_ms() - synced >= 1000) {
            if (fsync(file_fd)) { failed = 1; break; }
            synced = clock_ms(); dirty = 0;
        }
    }
    if (file_fd >= 0) {
        if (fsync(file_fd)) failed = 1;
        close(file_fd);
    }
    close(socket_fd);
    if (failed) perror("flight recorder storage");
    _exit(failed ? 1 : 0);
}
#endif

int flight_recorder_start(FlightRecorder *r, const char *path)
{
    return flight_recorder_start_bounded(r,path,FLIGHT_LOG_BYTES);
}

int flight_recorder_start_bounded(FlightRecorder *r, const char *path, size_t limit)
{
    int pair[2], fd; pid_t parent = getpid();
    char worker[512],socket_text[32],file_text[32],parent_text[32],limit_text[32],*slash;
    ssize_t length;
    memset(r, 0, sizeof(*r)); r->fd = -1;
    if (!path) return 0;
    if (limit<FLIGHT_RECORD_BYTES || limit>FLIGHT_LOG_MAX_BYTES) { errno=EINVAL;return -1; }
    if (strlen(path) > 480) { errno = ENAMETOOLONG; return -1; }
    length=readlink("/proc/self/exe",worker,sizeof(worker)-32);
    if(length<0 || (size_t)length>=sizeof(worker)-32)return -1;
    worker[length]=0;slash=strrchr(worker,'/');
    if(!slash)return -1;
    strcpy(slash+1,"flight_recorder_worker");
    if(access(worker,X_OK))return -1;
    fd = open(path, O_CREAT | O_APPEND | O_WRONLY, 0644);
    if (fd < 0) return -1;
    if (socketpair(AF_UNIX, SOCK_DGRAM, 0, pair)) { close(fd); return -1; }
    /* A second diagnostic worker must not inherit the first one's sender. */
    if (fcntl(pair[0],F_SETFD,FD_CLOEXEC)) {
        close(pair[0]);close(pair[1]);close(fd);return -1;
    }
    snprintf(socket_text,sizeof(socket_text),"%d",pair[1]);
    snprintf(file_text,sizeof(file_text),"%d",fd);
    snprintf(parent_text,sizeof(parent_text),"%ld",(long)parent);
    snprintf(limit_text,sizeof(limit_text),"%lu",(unsigned long)limit);
    r->pid = fork();
    if (!r->pid) {
        /* BusyBox pidof also identifies the executable inode. Use a distinct
         * worker executable, not only a renamed fork of the policy binary. */
        close(pair[0]);
        prctl(PR_SET_PDEATHSIG,SIGTERM);
        if(getppid()!=parent)_exit(1);
        execl(worker,"drone-recorder",socket_text,file_text,path,parent_text,limit_text,(char *)NULL);
        _exit(1);
    }
    close(pair[1]); close(fd);
    if (r->pid < 0) { close(pair[0]); return -1; }
    r->fd = pair[0];
    return 0;
}

#ifdef FLIGHT_RECORDER_WORKER
int main(int argc,char **argv)
{
    if(argc!=6)return 2;
    size_t limit=(size_t)strtoul(argv[5],NULL,10);
    if (limit<FLIGHT_RECORD_BYTES || limit>FLIGHT_LOG_MAX_BYTES)return 2;
    record_loop(atoi(argv[1]),atoi(argv[2]),argv[3],(pid_t)atol(argv[4]),limit);
    return 1;
}
#endif

void flight_recorder_submit(FlightRecorder *r, const char *line)
{
    size_t n = strlen(line);
    if (r->fd < 0 || !n || n >= FLIGHT_RECORD_BYTES || line[n-1] != '\n' ||
        send(r->fd, line, n, MSG_DONTWAIT | MSG_NOSIGNAL) != (ssize_t)n) ++r->dropped;
    else ++r->submitted;
}

void flight_recorder_check(FlightRecorder *r)
{
    if (r->pid > 0 && waitpid(r->pid, NULL, WNOHANG) == r->pid) {
        close(r->fd); r->fd = -1; r->pid = 0;
    }
}

void flight_recorder_stop(FlightRecorder *r)
{
    if (r->fd >= 0) {
        /* Wait only during shutdown, after RC has been made safe and closed. */
        if (send(r->fd, "", 0, MSG_DONTWAIT | MSG_NOSIGNAL) < 0 && r->pid > 0)
            kill(r->pid, SIGTERM);
        close(r->fd); r->fd = -1;
    }
    if (r->pid > 0) {
        while (waitpid(r->pid, NULL, 0) < 0 && errno == EINTR) {}
        r->pid = 0;
    }
}
