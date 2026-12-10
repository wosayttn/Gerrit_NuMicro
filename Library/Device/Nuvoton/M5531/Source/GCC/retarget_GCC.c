/**************************************************************************//**
 * @file     retarget_GCC.c
 * @version  V1.00
 * @brief    Debug Port and Semihost Setting Source File for GCC
 *
 * SPDX-License-Identifier: Apache-2.0
 * @copyright (C) 2023 Nuvoton Technology Corp. All rights reserved.
 ******************************************************************************/

#if defined (__GNUC__) && !defined(__ARMCC_VERSION)

#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include <errno.h>
#include "NuMicro.h"

/* Add dummy definition to suppress cppcheck unknownMacro error. */
#ifndef __ALIGNED
    #define __ALIGNED(x)    __attribute__((aligned(x)))
#endif

#ifndef   __WEAK
    #define __WEAK          __attribute__((weak))
#endif

#ifndef STDIN_ECHO
    #define STDIN_ECHO      0
#endif

/* Standard IO device handles. */
#ifndef STDIN_FILENO
    #define STDIN_FILENO        0x00
#endif

#ifndef STDOUT_FILENO
    #define STDOUT_FILENO       0x01
#endif

#ifndef STDERR_FILENO
    #define STDERR_FILENO       0x02
#endif

#define RETARGET(fun)       fun
#define IO_OUTPUT(len)      len

/*
 * This type is used by the _ I/O functions to denote an open
 * file.
 */
typedef int FILEHANDLE;

/*
 * Open a file. May return -1 if the file failed to open.
 */
extern FILEHANDLE _open(const char * /*name*/, int /*openmode*/);

/* Standard IO device name defines. */
const __WEAK char __stdin_name [] __ALIGNED(4) = "STDIN";
const __WEAK char __stdout_name[] __ALIGNED(4) = "STDOUT";
const __WEAK char __stderr_name[] __ALIGNED(4) = "STDERR";

#if defined (OS_USE_SEMIHOSTING)

#else
FILEHANDLE RETARGET(_open)(const char *name, int openmode)
{
    (void)openmode;

    if (strcmp(name, __stdin_name) == 0)
    {
        return (STDIN_FILENO);
    }

    if (strcmp(name, __stdout_name) == 0)
    {
        return (STDOUT_FILENO);
    }

    if (strcmp(name, __stderr_name) == 0)
    {
        return (STDERR_FILENO);
    }

    return -1;
}

int RETARGET(_write)(FILEHANDLE fh, const unsigned char *buf, unsigned int len, int mode)
{
    (void)mode;

    switch (fh)
    {
        case STDOUT_FILENO:
        case STDERR_FILENO:
        {
            unsigned int i;

            for (i = 0; i < len; i++)
            {
                stdout_putchar(buf[i]);
            }

            return IO_OUTPUT(len);
        }

        default:
            return EOF;
    }
}

int RETARGET(_read)(FILEHANDLE fh, unsigned char *buf, unsigned int len, int mode)
{
    (void)mode;

    memset(buf, 0, len);

    switch (fh)
    {
        case STDIN_FILENO:
        {
            int c;
            unsigned int i;

            i = 0;

            while (i < len)
            {
                c = stdin_getchar();

                if (c == EOF)
                {
                    return EOF;
                }

                buf[i] = (unsigned char)c;
#if (STDIN_ECHO != 0)
                stdout_putchar(c);
#endif

                if (((char)c == '\n') || ((char)c == '\r'))
                {
                    i++;
                    break;
                }

                i++;
            }

            return i;
        }

        default:
            return EOF;
    }
}

int RETARGET(_istty)(FILEHANDLE fh)
{
    switch (fh)
    {
        case STDIN_FILENO:
        case STDOUT_FILENO:
        case STDERR_FILENO:
            return 1;

        default:
            return 0;
    }
}

int RETARGET(_close)(FILEHANDLE fh)
{
    if (RETARGET(_istty(fh)))
    {
        return 0;
    }

    return -1;
}

int RETARGET(_seek)(FILEHANDLE fh, long pos)
{
    (void)fh;
    (void)pos;

    return -1;
}

int RETARGET(_ensure)(FILEHANDLE fh)
{
    (void)fh;

    return -1;
}

long RETARGET(_flen)(FILEHANDLE fh)
{
    if (RETARGET(_istty)(fh))
    {
        return 0;
    }

    return -1;
}

int RETARGET(_tmpnam)(char *name, int sig, unsigned maxlen)
{
    (void)name;
    (void)sig;
    (void)maxlen;

    return 1;
}

char *RETARGET(_command_string)(char *cmd, int len)
{
    (void)len;

    return cmd;
}

int RETARGET(_isatty)(int fd)
{
    if ((fd >= STDIN_FILENO) && (fd <= STDERR_FILENO))
    {
        return 1;
    }

    errno = EBADF;
    return 0;
}

int RETARGET(_lseek)(int fd, int ptr, int dir)
{
    (void)fd;
    (void)ptr;
    (void)dir;

    errno = EBADF;
    return -1;
}

int RETARGET(_fstat)(int fd, struct stat *st)
{
    if ((fd >= STDIN_FILENO) && (fd <= STDERR_FILENO))
    {
        st->st_mode = S_IFCHR;
        return 0;
    }

    errno = EBADF;
    return 0;
}

int RETARGET(_kill)(int pid, int sig)
{
    (void)pid;
    (void)sig;
    return (-1);
}

int RETARGET(_getpid)(void)
{
    return 1;
}

void RETARGET(_exit)(int return_code)
{
    char exit_code_buffer[32] = {0};
    const char *p             = exit_code_buffer;

    // Print out the exit code on the uart so any reader know how we exit.
    snprintf(exit_code_buffer,
             sizeof(exit_code_buffer),
             "Exit code: %d.\n"      // Let the readers know how we exit
             "\04\n",                // end-of-transmission
             return_code);

    while (*p != '\0')
    {
        stdout_putchar(*p++);
    }

    for (;;) {}
}

#if defined(__PICOLIBC__)
static int picolibc_putc(char c, FILE *file)
{
    (void)file;
    stdout_putchar((int)(unsigned char)c);
    return (int)(unsigned char)c;
}

static int picolibc_getc(FILE *file)
{
    int c;
    (void)file;
    c = stdin_getchar();
#if (STDIN_ECHO != 0)
    if (c != EOF)
    {
        stdout_putchar(c);
    }
#endif
    return c;
}

static FILE __stdio = FDEV_SETUP_STREAM(picolibc_putc, picolibc_getc, NULL, _FDEV_SETUP_RW);
FILE *const stdin   = &__stdio;
FILE *const stdout  = &__stdio;
FILE *const stderr  = &__stdio;

/* Picolibc (LLVM Embedded Toolchain) refers to the POSIX file syscalls by
   their plain names (open, close, read, write, lseek, unlink) - e.g. fopen()
   needs open/close/lseek. Newlib/GCC uses the underscore forms above
   (RETARGET(_open) etc.), and AC6/microlib needs neither, so these plain-name
   stubs are picolibc-only. They are __WEAK so a project that really
   implements file I/O overrides them, and they behave like the nosys stubs
   the GCC builds get (fail with ENOSYS): there is no filesystem on this
   target. Console I/O is unaffected - picolibc stdio (printf/puts) goes
   through picolibc_putc/picolibc_getc above, not through write/read. */
#include <fcntl.h>
__WEAK int open(const char *path, int flags, ...)
{
    (void)path;
    (void)flags;
    errno = ENOSYS;
    return -1;
}

__WEAK int close(int fd)
{
    (void)fd;
    errno = ENOSYS;
    return -1;
}

__WEAK ssize_t read(int fd, void *buf, size_t count)
{
    (void)fd;
    (void)buf;
    (void)count;
    errno = ENOSYS;
    return -1;
}

__WEAK ssize_t write(int fd, const void *buf, size_t count)
{
    (void)fd;
    (void)buf;
    (void)count;
    errno = ENOSYS;
    return -1;
}

__WEAK off_t lseek(int fd, off_t offset, int whence)
{
    (void)fd;
    (void)offset;
    (void)whence;
    errno = ENOSYS;
    return (off_t)-1;
}

__WEAK int unlink(const char *path)
{
    (void)path;
    errno = ENOSYS;
    return -1;
}
#else
int RETARGET(getchar)(void)
{
    return ((int)stdin_getchar());
}
#endif

#endif  // defined (OS_USE_SEMIHOSTING)
#endif  // defined (__GNUC__) && !defined(__ARMCC_VERSION)
