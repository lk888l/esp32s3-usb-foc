idf_component_register(SRCS "src/control.cpp" "src/current_observer.cpp" "src/reference_modes.cpp" "src/frictionless.cpp" "src/cogging.cpp" "src/flywheel.cpp"
    INCLUDE_DIRS "include" LDFRAGMENTS "knob_math.lf")
if(CONFIG_IDF_TARGET_ARCH_XTENSA)
    set_source_files_properties(src/current_observer.cpp src/cogging.cpp PROPERTIES COMPILE_OPTIONS "-O3;-mtext-section-literals")
endif()
