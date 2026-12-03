include(FetchContent)

FetchContent_Declare(openai_live_src
    URL https://codeload.github.com/openai/openai-live-esp32/tar.gz/fdfcc74afdaaab7c452ad2e7d8f2c62b5a02bd7e
    URL_HASH SHA256=c520c364466940219f85e29235b63ec59a7fccf2f896f3f399f355fa522361b7
    PATCH_COMMAND git apply --no-index --whitespace=nowarn "${EH_PROJECT_DIR}/esphub.patch"
)
FetchContent_GetProperties(openai_live_src)
if(NOT openai_live_src_POPULATED)
    FetchContent_Populate(openai_live_src)
endif()

set(OPENAI_LIVE_SRC_DIR "${openai_live_src_SOURCE_DIR}" CACHE PATH "Upstream openai/openai-live-esp32 source directory" FORCE)
set(LIVE_PEER_DEPS_DIR "${CMAKE_BINARY_DIR}/live_peer_deps" CACHE PATH "Prepared live_peer dependencies" FORCE)

if(NOT EXISTS "${LIVE_PEER_DEPS_DIR}/usrsctp/usrsctplib/usrsctp.h" OR NOT EXISTS "${LIVE_PEER_DEPS_DIR}/mbedtls/CMakeLists.txt")
    execute_process(
        COMMAND python3 -c "import sys; sys.path.insert(0, '${OPENAI_LIVE_SRC_DIR}/tools'); from pathlib import Path; from prepare_peer import prepare; prepare(Path('${LIVE_PEER_DEPS_DIR}'))"
        RESULT_VARIABLE _peer_rc
    )
    if(NOT _peer_rc EQUAL 0)
        message(FATAL_ERROR "prepare_peer.py failed with exit code ${_peer_rc}")
    endif()
endif()

set(ENV{LIVE_PEER_DEPS_DIR} "${LIVE_PEER_DEPS_DIR}")
list(APPEND EXTRA_COMPONENT_DIRS
    "${LIVE_PEER_DEPS_DIR}/mbedtls"
    "${OPENAI_LIVE_SRC_DIR}/components/live"
    "${OPENAI_LIVE_SRC_DIR}/components/live_esp32"
    "${OPENAI_LIVE_SRC_DIR}/components/live_peer"
)
