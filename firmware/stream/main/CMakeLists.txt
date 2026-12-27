idf_component_register(SRCS "bt_app_core.c"
                            "main.c"
                    INCLUDE_DIRS "." "../../../common")

# The PC already does the SBC compression: replace the library's encoder call
# with ours (see __wrap_SBC_Encoder in main.c).
idf_component_get_property(bt_dir bt COMPONENT_DIR)
target_include_directories(${COMPONENT_LIB} PRIVATE
    "${bt_dir}/host/bluedroid/external/sbc/encoder/include"
    "${bt_dir}/host/bluedroid/common/include"
    "${bt_dir}/host/bluedroid/stack/include"
    "${bt_dir}/common/include")
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=SBC_Encoder")
