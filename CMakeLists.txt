# SmartThermal as an ESP-IDF component. The core is plain C++: no IDF component is
# required (time, sensors and the heating output are handled by the caller).
idf_component_register(
    SRCS
        "src/core/smart_thermal_util.cpp"
        "src/core/smart_thermal_schedule.cpp"
        "src/core/smart_thermal_text.cpp"
        "src/core/smart_thermal_model.cpp"
        "src/core/smart_thermal_learn.cpp"
        "src/core/smart_thermal_room.cpp"
        "src/core/smart_thermal_room_text.cpp"
        "src/core/smart_thermal_binary.cpp"
    INCLUDE_DIRS
        "src/core"
)
