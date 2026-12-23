# Configure-time checks of the dependencies.
#
# The Pico SDK is not checked here: patches/001_pico-sdk_watchdog.patch is not
# needed, main/common/w55_clock_init.c implements it and checks the SDK version
# at compile time.

# T-0805 (final review c0): the code of the project relies on the socket layer of ioLibrary v3.3.0 (86f8d55) without a
# patch: recv() of a non-blocking TCP socket returns the data that is waiting (#193). The tag v3.3.0 was first published
# on 6e04604, whose recv() returns SOCK_BUSY then, and moved to 86f8d55 on 2026-12-17. The configure step fails unless
# Ethernet/socket.c is exactly the v3.3.0 file, so that another version or a changed socket.c is never built silently (a
# change after the configure step runs it again at the next build). SHA-256 of the file with CR removed, so it does not
# depend on the git line-ending settings.
function(w55_check_iolibrary wiznet_dir)
    set(path "${wiznet_dir}/Ethernet/socket.c")
    set(v330 "25a2a521244769e43a2d07be43584e797fc4028ad84859a4adbbb8a4b5236d34")
    # 6e04604, the commit of the first tag v3.3.0
    set(v330_first "d5f15b443d39e920beb6ab3c3b5b9acc1a0aeb36bd1ed888542adaebac0a3f8b")
    # b981401 (the version before v3.3.0), with and without the former patches/002
    set(old_patched  "313b2e58770af9de5a7ce6ad7e9722b5ed1824f7ada748096ad6bd42dde7954f")
    set(old_original "1821ba6e1014a70f628561865848af67ba9498ebd0b0a4e573bc01da7c012159")
    if(NOT EXISTS "${path}")
        message(FATAL_ERROR "ioLibrary not found: ${path} (git submodule update --init libraries/ioLibrary_Driver)")
    endif()
    # A later change of socket.c runs the configure step and this check again at the next build
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${path}")
    file(READ "${path}" content)
    string(REPLACE "\r" "" content "${content}")
    string(SHA256 actual "${content}")
    if((actual STREQUAL old_patched) OR (actual STREQUAL old_original))
        message(FATAL_ERROR
            "${path} is the ioLibrary version b981401, this project needs v3.3.0 without a patch.\n"
            "Drop the former patches/002 and update the submodule:\n"
            "  git -C libraries/ioLibrary_Driver checkout -- Ethernet/socket.c\n"
            "  git submodule update libraries/ioLibrary_Driver")
    elseif(actual STREQUAL v330_first)
        message(FATAL_ERROR
            "${path} is 6e04604, the first commit of the tag v3.3.0: its recv() returns SOCK_BUSY on a non-blocking\n"
            "TCP socket while data is waiting. Update the submodule to 86f8d55:\n"
            "  git submodule update libraries/ioLibrary_Driver")
    elseif(NOT actual STREQUAL v330)
        message(FATAL_ERROR
            "${path} differs from the ioLibrary version of this project.\n"
            "Use the submodule commit 86f8d55 (tag v3.3.0) without changes.")
    endif()
    message(STATUS "ioLibrary socket.c check passed (v3.3.0, 86f8d55): ${path}")
endfunction()
