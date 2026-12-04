cmake_minimum_required(VERSION 3.8)
project(mobile_server)

find_package(ament_cmake REQUIRED)

# Kod icermez derleme yok; Node dosyalari share/ altina kurulur.
# node_modules kurulumu: README.txt "EN COK KULLANILAN CALISTIRMA KONFIGURASYONU".
install(DIRECTORY src config launch docs media
  DESTINATION share/${PROJECT_NAME})
install(FILES package.json
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_program(NODE_EXECUTABLE node)
  # npm install yapilmamis temiz kopyada colcon test kirmizi olmasin.
  if(NODE_EXECUTABLE AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/node_modules/yaml")
    add_test(NAME mobile_server_js
      COMMAND ${NODE_EXECUTABLE} --test test/unit/
      WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
  else()
    message(WARNING "mobile_server: node ya da node_modules yok; JS testleri eklenmedi")
  endif()
endif()

ament_package()
