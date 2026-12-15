cmake_minimum_required(VERSION 3.8)
project(rosbot2r)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch urdf
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/tek_surucu.py DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS
  scripts/dinamik_yol_bulucu.py
  scripts/koridor_yayalari.py
  DESTINATION lib/${PROJECT_NAME}
)


install(DIRECTORY
  launch worlds rviz
  DESTINATION share/${PROJECT_NAME}
)


install(PROGRAMS
  scripts/yaya_yogunluk.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

install(PROGRAMS
  scripts/akilli_yol_bulucu.py
  scripts/nav2_adaptif_yonetici.py
  scripts/kosu_kaydet.py
  DESTINATION lib/${PROJECT_NAME}
)
