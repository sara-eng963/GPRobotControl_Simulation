/* Minimal newlib syscall stubs for the Tiva C Studio image (UART stdout only). */
#include <errno.h>
#include <sys/stat.h>
#include <sys/types.h>

int _close(int fd)
{
    (void)fd;
    return -1;
}

int _fstat(int fd, struct stat *st)
{
    (void)fd;
    st->st_mode = S_IFCHR;
    return 0;
}

int _isatty(int fd)
{
    return fd >= 0 && fd <= 2;
}

off_t _lseek(int fd, off_t offset, int whence)
{
    (void)fd;
    (void)offset;
    (void)whence;
    errno = ESPIPE;
    return (off_t)-1;
}

ssize_t _read(int fd, void *buffer, size_t length)
{
    (void)fd;
    (void)buffer;
    (void)length;
    errno = EBADF;
    return -1;
}

pid_t _getpid(void)
{
    return 1;
}

int _kill(pid_t pid, int signal_number)
{
    (void)pid;
    (void)signal_number;
    errno = EINVAL;
    return -1;
}
