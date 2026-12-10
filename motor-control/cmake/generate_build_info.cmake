if(NOT DEFINED OUTPUT_FILE OR NOT DEFINED PROFILE_LABEL)
  message(FATAL_ERROR "Missing isolated build identity/output")
endif()
file(WRITE "${OUTPUT_FILE}" "#pragma once\n#define BUILD_DATE_YYYYMMDD 20261203UL\n#define BUILD_TIME_HHMMSS 0UL\n#define BUILD_GIT_HASH \"${PROFILE_LABEL}\"\n")
