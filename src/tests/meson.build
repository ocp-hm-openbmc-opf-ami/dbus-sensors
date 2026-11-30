if not get_option('tests').allowed()
    subdir_done()
endif

gtest_dep = dependency('gtest', disabler: true, required: false)
gmock_dep = dependency('gmock', disabler: true, required: false)
if not gtest_dep.found() or not gmock_dep.found()
    gtest_proj = import('cmake').subproject('googletest', required: false)
    if gtest_proj.found()
        gtest_dep = declare_dependency(
            dependencies: [
                dependency('threads'),
                gtest_proj.dependency('gtest'),
                gtest_proj.dependency('gtest_main'),
            ],
        )
        gmock_dep = gtest_proj.dependency('gmock')
    else
        assert(
            not get_option('tests').allowed(),
            'Googletest is required if tests are enabled',
        )
    endif
else
    gtest_dep = declare_dependency(
        dependencies: [
            dependency('threads'),
            gtest_dep,
            dependency('gtest_main', required: false),
        ],
    )
endif

ut_deps_list = [gtest_dep]

ut_deps_list += default_deps

test(
    'test_utils',
    executable(
        'test_utils',
        'test_Utils.cpp',
        '../Utils.cpp',
        dependencies: ut_deps_list,
        implicit_include_directories: false,
        include_directories: src_inc,
    ),
)

test(
    'test_ipmb',
    executable(
        'test_ipmb',
        '../ipmb/IpmbSensor.cpp',
        '../Utils.cpp',
        '../ipmb/IpmbSDRSensor.cpp',
        'test_IpmbSensor.cpp',
        dependencies: ut_deps_list,
        link_with: [utils_a, thresholds_a, devicemgmt_a],
        implicit_include_directories: false,
        include_directories: src_inc,
    ),
)

test(
    'test_amdcpusensor_config',
    executable(
        'test_amdcpusensor_config',
        'test_AmdCpuSensorConfig.cpp',
        dependencies: ut_deps_list,
        implicit_include_directories: false,
        include_directories: src_inc,
    ),
)

test(
    'MCTPReactor',
    executable(
        'test_MCTPReactor',
        'test_MCTPReactor.cpp',
        '../mctp/MCTPReactor.cpp',
        '../mctp/MCTPEndpoint.cpp',
        dependencies: [gmock_dep, ut_deps_list, utils_dep],
        implicit_include_directories: false,
        include_directories: '../mctp',
    ),
)

test(
    'MCTPEndpoint',
    executable(
        'test_MCTPEndpoint',
        'test_MCTPEndpoint.cpp',
        '../mctp/MCTPEndpoint.cpp',
        dependencies: [gmock_dep, ut_deps_list, utils_dep],
        implicit_include_directories: false,
        include_directories: ['../mctp', '.'],
    ),
    timeout: 60,
    # Shares the private test D-Bus; run alone so fake services and
    # well-known names cannot leak between test binaries.
    is_parallel: false,
)

test(
    'NvidiaGPU',
    executable(
        'test_NvidiaGPU',
        'test_NvidiaGpuSensorTest.cpp',
        'test_NvidiaDeviceInventoryMctpVdm.cpp',
        gpusensor_sources,
        dependencies: [gmock_dep, ut_deps_list, utils_dep, mctpasio_dep],
        link_with: [thresholds_a],
        implicit_include_directories: false,
        include_directories: '../nvidia-gpu',
    ),
)

# Test-only include directory for shared helpers (TestBus.hpp, StubSensor.hpp).
ut_inc = [src_inc, include_directories('.')]

# Tests that call _Exit() (see QuickExit.hpp) must flush coverage data by
# themselves, so libgcov's __gcov_dump has to be linked in coverage builds.
gcov_dump_link_args = get_option('b_coverage') ? ['-Wl,-u,__gcov_dump'] : []

test(
    'test_sensorpaths',
    executable(
        'test_sensorpaths',
        'test_SensorPaths.cpp',
        dependencies: [ut_deps_list, utils_dep],
        implicit_include_directories: false,
        include_directories: ut_inc,
    ),
)

test(
    'test_filehandle',
    executable(
        'test_filehandle',
        'test_FileHandle.cpp',
        dependencies: [ut_deps_list, utils_dep],
        implicit_include_directories: false,
        include_directories: ut_inc,
    ),
)

test(
    'test_variantvisitors',
    executable(
        'test_variantvisitors',
        'test_VariantVisitors.cpp',
        dependencies: [ut_deps_list, utils_dep],
        implicit_include_directories: false,
        include_directories: ut_inc,
    ),
)

test(
    'test_devicemgmt',
    executable(
        'test_devicemgmt',
        'test_DeviceMgmt.cpp',
        dependencies: [ut_deps_list, devicemgmt_dep, utils_dep],
        implicit_include_directories: false,
        include_directories: ut_inc,
    ),
)

test(
    'test_thresholds',
    executable(
        'test_thresholds',
        'test_Thresholds.cpp',
        files('SysfsRedirect.cpp'),
        dependencies: [ut_deps_list, thresholds_dep, utils_dep, devicemgmt_dep],
        implicit_include_directories: false,
        link_args: ['-ldl'],
        include_directories: ut_inc,
    ),
    timeout: 120,
    # Shares the private test D-Bus; run alone so fake services and
    # well-known names cannot leak between test binaries.
    is_parallel: false,
)

test(
    'test_sensor',
    executable(
        'test_sensor',
        'test_Sensor.cpp',
        dependencies: [ut_deps_list, thresholds_dep, utils_dep, devicemgmt_dep],
        implicit_include_directories: false,
        include_directories: ut_inc,
    ),
    timeout: 120,
    # Shares the private test D-Bus; run alone so fake services and
    # well-known names cannot leak between test binaries.
    is_parallel: false,
)

test(
    'test_utils_dbus',
    executable(
        'test_utils_dbus',
        'test_UtilsDbus.cpp',
        dependencies: [ut_deps_list, utils_dep, devicemgmt_dep],
        implicit_include_directories: false,
        include_directories: ut_inc,
    ),
    timeout: 180,
    # Shares the private test D-Bus; run alone so fake services and
    # well-known names cannot leak between test binaries.
    is_parallel: false,
)

test(
    'MCTPDeviceRepository',
    executable(
        'test_MCTPDeviceRepository',
        'test_MCTPDeviceRepository.cpp',
        dependencies: [ut_deps_list, utils_dep],
        implicit_include_directories: false,
        include_directories: ['../mctp', '.'],
    ),
)

test(
    'test_selworker',
    executable(
        'test_selworker',
        'test_SelWorker.cpp',
        dependencies: [ut_deps_list, utils_dep],
        # Pull __gcov_dump from the static libgcov in coverage builds; the
        # test flushes coverage itself before _Exit() (see the test source).
        link_args: gcov_dump_link_args,
        implicit_include_directories: false,
        include_directories: ut_inc,
    ),
    timeout: 120,
    # Shares the private test D-Bus; run alone so fake services and
    # well-known names cannot leak between test binaries.
    is_parallel: false,
)

test(
    'test_external_sensor',
    executable(
        'test_external_sensor',
        # ExternalSensor.cpp and ExternalSensorMain.cpp are #included by the
        # test TU (main renamed), so they must not be listed here.
        'test_ExternalSensor.cpp',
        dependencies: [ut_deps_list, thresholds_dep, utils_dep],
        link_args: gcov_dump_link_args,
        implicit_include_directories: false,
        include_directories: ut_inc,
    ),
    timeout: 120,
    # Shares the private test D-Bus; run alone so fake services and
    # well-known names cannot leak between test binaries.
    is_parallel: false,
)

# Test-only libc path redirection for daemons with hard-coded sysfs paths.
sysfs_redirect_src = files('SysfsRedirect.cpp')

test(
    'test_sysfsredirect',
    executable(
        'test_sysfsredirect',
        'test_SysfsRedirect.cpp',
        sysfs_redirect_src,
        dependencies: [ut_deps_list],
        link_args: ['-ldl'],
        implicit_include_directories: false,
        include_directories: ut_inc,
    ),
)

test(
    'test_ipmb_dbus',
    executable(
        'test_ipmb_dbus',
        # IpmbSensorMain.cpp is #included by the test TU (main renamed).
        'test_IpmbSensorDbus.cpp',
        '../ipmb/IpmbSensor.cpp',
        '../Utils.cpp',
        '../ipmb/IpmbSDRSensor.cpp',
        dependencies: ut_deps_list,
        link_with: [utils_a, thresholds_a, devicemgmt_a],
        link_args: gcov_dump_link_args,
        implicit_include_directories: false,
        include_directories: ut_inc,
    ),
    timeout: 60,
    # Shares the private test D-Bus; run alone so fake services and
    # well-known names cannot leak between test binaries.
    is_parallel: false,
)

test(
    'test_exit_air_temp_sensor',
    executable(
        'test_exit_air_temp_sensor',
        # ExitAirTempSensor.cpp is #included by the test TU (main renamed).
        'test_ExitAirTempSensor.cpp',
        dependencies: [ut_deps_list, thresholds_dep, utils_dep],
        link_args: gcov_dump_link_args,
        implicit_include_directories: false,
        include_directories: ut_inc,
    ),
    timeout: 120,
    # Shares the private test D-Bus; run alone so fake services and
    # well-known names cannot leak between test binaries.
    is_parallel: false,
)

test(
    'test_damagedsensor',
    executable(
        'test_damagedsensor',
        # DamagedMain.cpp is #included by the test TU (main renamed).
        'test_DamagedSensor.cpp',
        '../damaged-sensor/DamagedSensor.cpp',
        dependencies: [ut_deps_list, devicemgmt_dep, thresholds_dep, utils_dep],
        link_args: gcov_dump_link_args,
        implicit_include_directories: false,
        include_directories: ut_inc,
    ),
    timeout: 60,
    # Shares the private test D-Bus; run alone so fake services and
    # well-known names cannot leak between test binaries.
    is_parallel: false,
)

test(
    'test_digitaldiscrete',
    executable(
        'test_digitaldiscrete',
        # DigitalDiscreteMain.cpp is #included by the test TU (main renamed).
        'test_DigitalDiscrete.cpp',
        '../digital/DigitalDiscrete.cpp',
        dependencies: [ut_deps_list, utils_dep],
        link_args: gcov_dump_link_args,
        implicit_include_directories: false,
        # The digital sources use <DigitalDiscrete.hpp>.
        include_directories: [ut_inc, include_directories('../digital')],
    ),
    timeout: 60,
    is_parallel: false,
)

if get_option('cable-monitor').allowed()
    test(
        'test_cablemonitor',
        executable(
            'test_cablemonitor',
            # CableMonitor.cpp is #included by the test TU (main renamed).
            'test_CableMonitor.cpp',
            sysfs_redirect_src,
            '../cable-monitor/CableConfig.cpp',
            '../cable-monitor/CableEvents.cpp',
            dependencies: [
                ut_deps_list,
                utils_dep,
                phosphor_dbus_interfaces_dep,
                notifywatch_dep,
                entitymanagerinterface_dep,
            ],
            link_args: ['-ldl'] + gcov_dump_link_args,
            implicit_include_directories: false,
            include_directories: ut_inc,
        ),
        timeout: 120,
        is_parallel: false,
    )
endif

test(
    'test_psusensor',
    executable(
        'test_psusensor',
        'test_PSUSensor.cpp',
        '../psu/PSUSensor.cpp',
        '../psu/PSUEvent.cpp',
        dependencies: [
            ut_deps_list,
            devicemgmt_dep,
            gpiodcxx,
            pwmsensor_dep,
            thresholds_dep,
            utils_dep,
        ],
        implicit_include_directories: false,
        include_directories: [ut_inc, include_directories('../psu')],
    ),
    timeout: 120,
    # Shares the private test D-Bus; run alone so fake services and
    # well-known names cannot leak between test binaries.
    is_parallel: false,
)

test(
    'test_psusensormain',
    executable(
        'test_psusensormain',
        # PSUSensorMain.cpp is #included by the test TU (main renamed).
        'test_PSUSensorMain.cpp',
        sysfs_redirect_src,
        '../psu/PSUSensor.cpp',
        '../psu/PSUEvent.cpp',
        dependencies: [
            ut_deps_list,
            devicemgmt_dep,
            gpiodcxx,
            pwmsensor_dep,
            thresholds_dep,
            utils_dep,
        ],
        link_args: ['-ldl'] + gcov_dump_link_args,
        implicit_include_directories: false,
        include_directories: [ut_inc, include_directories('../psu')],
    ),
    timeout: 120,
    # Shares the private test D-Bus; run alone so fake services and
    # well-known names cannot leak between test binaries.
    is_parallel: false,
)

test(
    'test_fan',
    executable(
        'test_fan',
        # FanMain.cpp is #included by the test TU (main renamed).
        'test_Fan.cpp',
        sysfs_redirect_src,
        '../fan/PresenceGpio.cpp',
        '../fan/TachSensor.cpp',
        '../PwmSensor.cpp',
        dependencies: [
            ut_deps_list,
            devicemgmt_dep,
            gpiodcxx,
            thresholds_dep,
            utils_dep,
        ],
        link_args: ['-ldl'] + gcov_dump_link_args,
        implicit_include_directories: false,
        include_directories: [ut_inc, include_directories('../fan')],
    ),
    timeout: 120,
    # Shares the private test D-Bus; run alone so fake services and
    # well-known names cannot leak between test binaries.
    is_parallel: false,
)

test(
    'test_hwmontemp',
    executable(
        'test_hwmontemp',
        # HwmonTempMain.cpp is #included by the test TU (main renamed).
        'test_HwmonTemp.cpp',
        sysfs_redirect_src,
        '../hwmon-temp/HwmonTempSensor.cpp',
        dependencies: [
            ut_deps_list,
            devicemgmt_dep,
            thresholds_dep,
            utils_dep,
        ],
        link_args: ['-ldl'] + gcov_dump_link_args,
        implicit_include_directories: false,
        include_directories: [ut_inc, include_directories('../hwmon-temp')],
    ),
    timeout: 120,
    # Shares the private test D-Bus; run alone so fake services and
    # well-known names cannot leak between test binaries.
    is_parallel: false,
)

test(
    'test_adc',
    executable(
        'test_adc',
        # ADCSensorMain.cpp is #included by the test TU (main renamed).
        'test_ADC.cpp',
        sysfs_redirect_src,
        '../adc/ADCSensor.cpp',
        dependencies: [ut_deps_list, gpiodcxx, thresholds_dep, utils_dep, devicemgmt_dep],
        link_args: ['-ldl'] + gcov_dump_link_args,
        implicit_include_directories: false,
        include_directories: [ut_inc, include_directories('../adc')],
    ),
    timeout: 120,
    # Shares the private test D-Bus; run alone so fake services and
    # well-known names cannot leak between test binaries.
    is_parallel: false,
)

test(
    'test_dbusadc',
    executable(
        'test_dbusadc',
        # DBusADCSensorMain.cpp is #included by the test TU (main renamed).
        'test_DBusADC.cpp',
        '../dbus-adc/DBusADCSensor.cpp',
        dependencies: [
            ut_deps_list,
            devicemgmt_dep,
            gpiodcxx,
            thresholds_dep,
            utils_dep,
        ],
        link_args: gcov_dump_link_args,
        implicit_include_directories: false,
        include_directories: [ut_inc, include_directories('../dbus-adc')],
    ),
    timeout: 120,
    # Shares the private test D-Bus; run alone so fake services and
    # well-known names cannot leak between test binaries.
    is_parallel: false,
)

test(
    'test_mcutempsensor',
    executable(
        'test_mcutempsensor',
        # MCUTempSensor.cpp is #included by the test TU (main renamed).
        'test_MCUTempSensor.cpp',
        sysfs_redirect_src,
        dependencies: [ut_deps_list, devicemgmt_dep, i2c, thresholds_dep, utils_dep],
        link_args: ['-ldl'] + gcov_dump_link_args,
        implicit_include_directories: false,
        include_directories: [ut_inc, include_directories('../mcu')],
    ),
    timeout: 120,
    # Shares the private test D-Bus; run alone so fake services and
    # well-known names cannot leak between test binaries.
    is_parallel: false,
)

test(
    'test_smbpbi',
    executable(
        'test_smbpbi',
        # SmbpbiSensor.cpp is #included by the test TU (main renamed).
        'test_Smbpbi.cpp',
        sysfs_redirect_src,
        dependencies: [ut_deps_list, devicemgmt_dep, i2c, thresholds_dep, utils_dep],
        link_args: ['-ldl'] + gcov_dump_link_args,
        implicit_include_directories: false,
        include_directories: [ut_inc, include_directories('../smbpbi')],
    ),
    timeout: 120,
    # Shares the private test D-Bus; run alone so fake services and
    # well-known names cannot leak between test binaries.
    is_parallel: false,
)

test(
    'test_intrusion',
    executable(
        'test_intrusion',
        # IntrusionSensorMain.cpp is #included by the test TU (main renamed).
        'test_Intrusion.cpp',
        sysfs_redirect_src,
        '../intrusion/ChassisIntrusionSensor.cpp',
        dependencies: [
            ut_deps_list,
            devicemgmt_dep,
            gpiodcxx,
            i2c,
            utils_dep,
        ],
        link_args: ['-ldl'] + gcov_dump_link_args,
        implicit_include_directories: false,
        include_directories: [ut_inc, include_directories('../intrusion')],
    ),
    timeout: 180,
    # Shares the private test D-Bus; run alone so fake services and
    # well-known names cannot leak between test binaries.
    is_parallel: false,
)

test(
    'test_nvme',
    executable(
        'test_nvme',
        # NVMeSensorMain.cpp is #included by the test TU (main renamed).
        'test_NVMe.cpp',
        sysfs_redirect_src,
        '../nvme/NVMeSensor.cpp',
        '../nvme/NVMeBasicContext.cpp',
        dependencies: [
            ut_deps_list,
            devicemgmt_dep,
            i2c,
            thresholds_dep,
            utils_dep,
            threads,
        ],
        link_args: ['-ldl'] + gcov_dump_link_args,
        implicit_include_directories: false,
        include_directories: [ut_inc, include_directories('../nvme')],
    ),
    timeout: 180,
    # Shares the private test D-Bus; run alone so fake services and
    # well-known names cannot leak between test binaries.
    is_parallel: false,
)

if get_option('intel-cpu').allowed()
    test(
        'test_intelcpu',
        executable(
            'test_intelcpu',
            # IntelCPUSensorMain.cpp is #included by the test TU (main
            # renamed); the libpeci calls it makes are replaced by fakes
            # defined in the test.
            'test_IntelCPU.cpp',
            sysfs_redirect_src,
            '../intel-cpu/IntelCPUSensor.cpp',
            dependencies: [
                ut_deps_list,
                devicemgmt_dep,
                gpiodcxx,
                thresholds_dep,
                utils_dep,
                peci_dep,
                udev_dep,
            ],
            # pollCPUSensors() runs in a stackful coroutine (Boost.Context).
            link_args: ['-ldl', '-lboost_context'] + gcov_dump_link_args,
            implicit_include_directories: false,
            include_directories: [
                ut_inc,
                intel_cpu_inc,
                include_directories('../intel-cpu'),
            ],
        ),
        timeout: 180,
        # Shares the private test D-Bus; run alone so fake services and
        # well-known names cannot leak between test binaries.
        is_parallel: false,
    )
endif

test(
    'test_apisensor',
    executable(
        'test_apisensor',
        # APISensorMain.cpp is #included by the test TU (main renamed); the
        # vendor library functions are fakes exported from the executable
        # and resolved with dlsym(dlopen(nullptr)).
        'test_APISensor.cpp',
        sysfs_redirect_src,
        '../apisensor/APISensor.cpp',
        dependencies: [
            ut_deps_list,
            gpiodcxx,
            i2c,
            thresholds_dep,
            utils_dep,
        ],
        export_dynamic: true,
        link_args: ['-ldl', '-lboost_context'] + gcov_dump_link_args,
        implicit_include_directories: false,
        include_directories: [
            ut_inc,
            include_directories('..'),
            include_directories('../apisensor'),
        ],
    ),
    timeout: 180,
    is_parallel: false,
)

if get_option('nvidia-gpu').allowed()
    test(
        'test_nvidiagpudevices',
        executable(
            'test_nvidiagpudevices',
            # NvidiaGpuSensorMain.cpp is #included by the test TU (main
            # renamed). MctpRequester.cpp is deliberately not linked: the
            # test supplies a fake MctpRequester that answers from canned
            # responses instead of an AF_MCTP socket.
            'test_NvidiaGpuDevices.cpp',
            files(
                '../nvidia-gpu/Inventory.cpp',
                '../nvidia-gpu/NvidiaDeviceDiscovery.cpp',
                '../nvidia-gpu/NvidiaDriverInformation.cpp',
                '../nvidia-gpu/NvidiaEthPort.cpp',
                '../nvidia-gpu/NvidiaGpuDevice.cpp',
                '../nvidia-gpu/NvidiaGpuEnergySensor.cpp',
                '../nvidia-gpu/NvidiaGpuMctpVdm.cpp',
                '../nvidia-gpu/NvidiaGpuPowerPeakReading.cpp',
                '../nvidia-gpu/NvidiaGpuPowerSensor.cpp',
                '../nvidia-gpu/NvidiaGpuSensor.cpp',
                '../nvidia-gpu/NvidiaGpuVoltageSensor.cpp',
                '../nvidia-gpu/NvidiaPcieDevice.cpp',
                '../nvidia-gpu/NvidiaPcieInterface.cpp',
                '../nvidia-gpu/NvidiaPciePort.cpp',
                '../nvidia-gpu/NvidiaPciePortMetrics.cpp',
                '../nvidia-gpu/NvidiaSmaDevice.cpp',
                '../nvidia-gpu/OcpMctpVdm.cpp',
            ),
            dependencies: [ut_deps_list, utils_dep, mctpasio_dep],
            link_with: [thresholds_a],
            link_args: gcov_dump_link_args,
            implicit_include_directories: false,
            include_directories: [
                ut_inc,
                include_directories('../nvidia-gpu'),
                include_directories('../..'),
            ],
        ),
        timeout: 240,
        is_parallel: false,
    )
endif

test(
    'test_mctpreactormain',
    executable(
        'test_mctpreactormain',
        # MCTPReactorMain.cpp is #included by the test TU (main renamed).
        'test_MCTPReactorMain.cpp',
        '../mctp/MCTPReactor.cpp',
        '../mctp/MCTPEndpoint.cpp',
        dependencies: [ut_deps_list, utils_dep],
        link_args: gcov_dump_link_args,
        implicit_include_directories: false,
        include_directories: [ut_inc, include_directories('../mctp')],
    ),
    timeout: 120,
    is_parallel: false,
)

test(
    'test_watchdogsensor',
    executable(
        'test_watchdogsensor',
        'test_WatchdogSensor.cpp',
        '../system/WatchdogSensor.cpp',
        dependencies: [ut_deps_list, utils_dep],
        link_args: gcov_dump_link_args,
        implicit_include_directories: false,
        include_directories: [ut_inc, include_directories('../system')],
    ),
    timeout: 120,
    is_parallel: false,
)

if get_option('leakdetector').allowed()
    test(
        'test_leakdetector',
        executable(
            'test_leakdetector',
            # LeakDetectionManager.cpp is #included by the test TU (main
            # renamed).
            'test_LeakDetector.cpp',
            '../leakdetector/LeakGPIODetector.cpp',
            '../leakdetector/LeakEvents.cpp',
            '../SystemdInterface.cpp',
            dependencies: [
                ut_deps_list,
                utils_dep,
                phosphor_dbus_interfaces_dep,
                gpiodcxx,
                gpiointerface_dep,
                entitymanagerinterface_dep,
            ],
            link_args: gcov_dump_link_args,
            implicit_include_directories: false,
            include_directories: [ut_inc, include_directories('../leakdetector')],
        ),
        timeout: 180,
        is_parallel: false,
    )
endif

# Built whether or not the amdcpusensor daemon itself is enabled.
test(
    'test_amdcpusensor',
    executable(
        'test_amdcpusensor',
        # AmdCpuSensorMain.cpp is #included by the test TU (main
        # renamed).
        'test_AmdCpuSensor.cpp',
        sysfs_redirect_src,
        '../amd-cpu/AmdCpuSensor.cpp',
        '../amd-cpu/AmdCpuDeviceReader.cpp',
        dependencies: [ut_deps_list, thresholds_dep, utils_dep],
        link_args: ['-ldl'] + gcov_dump_link_args,
        implicit_include_directories: false,
        include_directories: [ut_inc, include_directories('../amd-cpu')],
    ),
    timeout: 180,
    is_parallel: false,
)

test(
    'test_mctpasioendpoint',
    executable(
        'test_mctpasioendpoint',
        'test_MctpAsioEndpoint.cpp',
        dependencies: [ut_deps_list, utils_dep, mctpasio_dep],
        implicit_include_directories: false,
        include_directories: ut_inc,
    ),
)

test(
    'test_notifywatch',
    executable(
        'test_notifywatch',
        'test_NotifyWatch.cpp',
        dependencies: [ut_deps_list, utils_dep, notifywatch_dep],
        link_args: gcov_dump_link_args,
        implicit_include_directories: false,
        include_directories: ut_inc,
    ),
    timeout: 60,
    is_parallel: false,
)

test(
    'test_pwmsensor',
    executable(
        'test_pwmsensor',
        'test_PwmSensor.cpp',
        sysfs_redirect_src,
        '../PwmSensor.cpp',
        dependencies: [ut_deps_list, utils_dep],
        link_args: ['-ldl'] + gcov_dump_link_args,
        implicit_include_directories: false,
        include_directories: ut_inc,
    ),
    timeout: 120,
    is_parallel: false,
)
