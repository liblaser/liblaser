# liblaser - Library for Accessing SCSI External Readers.
#
# Builds liblaser.a, a static archive with a single member exporting exactly
# the public API, and installs it with laser.h, laser_disc.h, laser_fs.h,
# laser_version.h and liblaser.pc.
#
# Layout:
#   include/            - the public headers; include/meson.build
#   src/                - registry.c / usb.c / bot.c / disc.c / fs.c, the SCSI layer
#                         scsi.c / ready.c / read.c / medium.c, ioctl.c on
#                         top of it, and the
#                         internal headers; src/meson.build
#   contrib/libusb/     - vendored libusb 1.0.30, a complete upstream release
#                         tree. Compiled here rather than through its own
#                         configure; its Android config.h is the one upstream
#                         ships at contrib/libusb/android/config.h for its own
#                         ndk-build, which is why the whole tree is vendored.
#   contrib/libudfread/ - vendored libudfread, used by src/disc.c and
#                         src/fs.c. udfread.c only includes config.h behind
#                         HAVE_CONFIG_H, which is never defined here.
#   contrib/libudfread-patches/
#                       - liblaser's changes to libudfread, applied to a copy
#                         of udfread.c in the build directory: the vendored
#                         tree stays upstream's.
#   tools/confine.py    - the symbol confinement step, see src/meson.build.
#   tests/              - the tests, against simulated devices: built with
#                         -Dtests=true, see tests/meson.build.
#
# The vendored trees are upstream's as released, so they are described here
# rather than given a meson.build of their own.

project('liblaser', 'c',
    version: '0.5.1',
    license: 'LGPL-2.1-or-later',
    meson_version: '>= 0.60.0',
    # GNU C11: _Static_assert in bot.c, and ##__VA_ARGS__ in LOG_QUIRK().
    default_options: ['c_std=gnu11'])

cc = meson.get_compiler('c')
threads_dep = dependency('threads')

libusb_inc = include_directories('contrib/libusb/libusb')
libudfread_inc = include_directories('contrib/libudfread/src')

# Vendored libusb, Linux/POSIX backend only. This is upstream's Android list
# (android/jni/libusb.mk). linux_netlink.c is not optional even though nothing
# here enumerates: linux_usbfs.c references linux_netlink_start_event_monitor()
# behind a runtime test, so leaving it out is an undefined symbol at link time.
#
# The config directory is on this target's include path only: it holds a file
# called config.h, and only libusb asks for one.
libusb_internal = static_library('laser-libusb',
    files(
        'contrib/libusb/libusb/core.c',
        'contrib/libusb/libusb/descriptor.c',
        'contrib/libusb/libusb/hotplug.c',
        'contrib/libusb/libusb/io.c',
        'contrib/libusb/libusb/strerror.c',
        'contrib/libusb/libusb/sync.c',
        'contrib/libusb/libusb/os/linux_usbfs.c',
        'contrib/libusb/libusb/os/linux_netlink.c',
        'contrib/libusb/libusb/os/events_posix.c',
        'contrib/libusb/libusb/os/threads_posix.c',
    ),
    include_directories: [
        include_directories('contrib/libusb/android'),
        include_directories('contrib/libusb/libusb/os'),
        libusb_inc,
    ],
    dependencies: threads_dep,
    gnu_symbol_visibility: 'hidden',
    override_options: ['warning_level=0'],
    install: false)

# Vendored libudfread. Not default_blockinput.c (src/disc.c and src/fs.c
# supply their own SCSI-backed block input) and not udfread-version.c (only
# referenced when HAVE_UDFREAD_VERSION_H is defined, by libudfread's own
# build).
#
# udfread.c is compiled patched: 0001 reads the sparable partitions Windows
# writes on rewritable discs, and partitions numbered other than 0. patch
# writes the patched copy into the build directory (-o), the vendored file
# left as it is; given the file to patch, it ignores the paths in the patch.
# The copy's #include "..." still find libudfread's headers, through
# libudfread_inc. Remade when either input changes.
patch_prog = find_program('patch')
libudfread_patched = custom_target('laser-udfread-patched',
    input: files(
        'contrib/libudfread/src/udfread.c',
        'contrib/libudfread-patches/0001-Read-sparable-partitions-and-partitions-numbered-oth.patch',
    ),
    output: 'udfread.c',
    command: [patch_prog, '--quiet', '--force', '-o', '@OUTPUT@', '@INPUT0@', '@INPUT1@'])

libudfread_internal = static_library('laser-udfread',
    libudfread_patched,
    files('contrib/libudfread/src/ecma167.c'),
    include_directories: libudfread_inc,
    gnu_symbol_visibility: 'hidden',
    override_options: ['warning_level=0'],
    install: false)

# Found here, where tools/ is: src/meson.build runs it.
confine = find_program('tools/confine.py')

# The public headers first: src/ compiles against them.
subdir('include')
subdir('src')

if get_option('tests')
    subdir('tests')
endif
