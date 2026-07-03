# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file Copyright.txt or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION 3.5)

file(MAKE_DIRECTORY
  "/home/arvito/esp/esp-idf/components/bootloader/subproject"
  "/home/arvito/Downloads/elrs_crsf/build/bootloader"
  "/home/arvito/Downloads/elrs_crsf/build/bootloader-prefix"
  "/home/arvito/Downloads/elrs_crsf/build/bootloader-prefix/tmp"
  "/home/arvito/Downloads/elrs_crsf/build/bootloader-prefix/src/bootloader-stamp"
  "/home/arvito/Downloads/elrs_crsf/build/bootloader-prefix/src"
  "/home/arvito/Downloads/elrs_crsf/build/bootloader-prefix/src/bootloader-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "/home/arvito/Downloads/elrs_crsf/build/bootloader-prefix/src/bootloader-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "/home/arvito/Downloads/elrs_crsf/build/bootloader-prefix/src/bootloader-stamp${cfgdir}") # cfgdir has leading slash
endif()
