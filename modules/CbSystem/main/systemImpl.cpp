// SPDX-License-Identifier: Apache-2.0
// Copyright chargebyte GmbH, Pionix GmbH and Contributors to EVerest

#include "systemImpl.hpp"

#include <chrono>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <systemd/sd-bus.h>
#include <thread>
#include <vector>

#include <unistd.h>

#include <utils/date.hpp>

#include <everest/run_application/run_application.hpp>

using namespace everest::run_application;

namespace module {
namespace main {

namespace fs = std::filesystem;
using namespace std::literals::chrono_literals;

const std::string CONSTANTS = "constants.env";
const std::string DIAGNOSTICS_UPLOADER = "diagnostics_uploader.sh";
const std::string FIRMWARE_UPDATER = "firmware_updater.sh";
const std::string SIGNED_FIRMWARE_DOWNLOADER = "signed_firmware_downloader.sh";
const std::string SIGNED_FIRMWARE_INSTALLER = "signed_firmware_installer.sh";
const fs::path MARKER_FILE_PATH = "/var/lib/everest/.ocpp_fw_installed";
const std::string BOOT_REASON_KEY = "ocpp_boot_reason";

static const char* const diagnostic_files[] = {"/tmp/commands.log", /* must always be the first entry */
                                               "/etc/everest/config.yaml",
                                               "/etc/everest/ocpp-config.json",
                                               "/usr/share/secc/VERSION",
                                               "/etc/os-release",
                                               "/tmp/everest_ocpp_logs",
                                               "/var/lib/everest/ocpp16",
                                               nullptr};

static const char* const diagnostic_commands[] = {
    "df",
    "dmesg",
    "ifconfig",
    "ps ax",
    "lsblk",
    "lsusb",
    "cat /proc/meminfo",
    "uptime",
    "timedatectl status",
    "[ -d /sys/bus/i2c/devices/0-0052 ] && hwclock --param-get bsm",
    "cat /sys/kernel/debug/gpio",
    "cat /sys/kernel/debug/pwm",
    "[ -f /sys/kernel/debug/eth1/info ] && cat /sys/kernel/debug/eth1/info",
    "[ -f /sys/kernel/debug/eth2/info ] && cat /sys/kernel/debug/eth2/info",
    "ethtool eth0",
    "ethtool -S eth1",
    "[ -x /usr/bin/plctool ] && plctool -r -i eth1",
    "ethtool eth1",
    "{ ethtool eth1 | grep -q PLCA; } && ethtool --get-plca-cfg eth1",
    "ethtool -S eth2",
    "[ -x /usr/bin/plctool ] && plctool -r -i eth2 FF:FF:FF:FF:FF:FF",
    "[ -x /usr/bin/plctool ] && plcstat -t -i eth2",
    "[ -x /usr/bin/plcID ] && [ \"$(plcID -i eth2 -M)\" = '50:D3:E4:93:3F:85:5B:70:40:78:4D:F8:15:AA:8D:B7' ]"
    " && echo 'Warning: HomePlugAV default key set on mains interface!'",
    "fw_printenv",
    "fw_printenv -c /etc/baptism-data.config serial",
    "md5sum /boot/*.dtb",
    "ls -Rl1 /etc/everest/certs/",
    "ls -Rl1 /usr/libexec/everest/modules/",
    "rauc status --detailed",
    "cat /proc/tty/driver/IMX-uart",
    "grep \"\" /sys/bus/iio/devices/iio\\:device0/in_voltage?_raw",
    "mosquitto_sub -v -t '#' -W 1",
    "[ -c /dev/i2c-3 ] && i2cdetect -y 3",
    "mmc extcsd read /dev/mmcblk0",
    "journalctl --no-pager -u everest",
    nullptr};

// FIXME (aw): this function needs to be refactored into some kind of utility library
fs::path create_temp_file(const fs::path& dir, const std::string& prefix) {
    const std::string fn_template = (dir / prefix).string() + "XXXXXX" + std::string(1, '\0');
    std::vector<char> fn_template_buffer {fn_template.begin(), fn_template.end()};

    // mkstemp needs to have at least 6 XXXXXX at the end and it will replace these
    // with a valid file name
    auto fd = mkstemp(fn_template_buffer.data());

    if (fd == -1) {
        EVLOG_AND_THROW(Everest::EverestBaseRuntimeError("Failed to create temporary file at: " + fn_template));
    }

    // close the file descriptor
    close(fd);
    fs::path temp_fn {fn_template_buffer.data()};
    return temp_fn;
}

void systemImpl::init() {
    this->scripts_path = mod->info.paths.libexec;
    this->log_upload_running = false;
    this->firmware_download_running = false;
    this->firmware_installation_running = false;
    this->standard_firmware_update_running = false;

    if (fs::exists(MARKER_FILE_PATH)) {
        this->boot_reason = types::system::BootReason::FirmwareUpdate;
    }
}

enum class PartitionType {
    Active,
    Inactive
};

static std::string get_partition(PartitionType part_type) {
    std::string rauc_status_search;
    switch (part_type) {
    case PartitionType::Active:
        rauc_status_search = "booted";
        break;
    case PartitionType::Inactive:
        rauc_status_search = "inactive";
        break;
    }

    const std::string shell_cmd = R"(rauc status | sed "s/$(printf '\033')\[[0-9;]*m//g" | awk '/rootfs\./ && /)" +
                                  rauc_status_search + R"(/ {gsub(/\[|\]/, "", $2); print $2}')";
    const CmdOutput cmd_output = run_application("sh", std::vector<std::string> {"-c", shell_cmd});
    auto output = cmd_output.output;

    // remove trailing newlines
    while (!output.empty() && (output.back() == '\n' || output.back() == '\r')) {
        output.pop_back();
    }
    return output;
}

void systemImpl::ready() {
    check_update_marker();
}

void systemImpl::check_update_marker() {
    // In case the firmware-update marker file exists, we need to check if the firmware update was successful
    // and publish the status.
    if (fs::exists(MARKER_FILE_PATH)) {
        std::ifstream marker_file(MARKER_FILE_PATH);
        std::string partition;
        std::string request_id;

        std::string line1, line2;
        if (std::getline(marker_file, line1) && std::getline(marker_file, line2)) {
            partition = line1;
            request_id = line2;
        }

        if (partition == get_partition(PartitionType::Active)) {
            this->publish_firmware_update_status(
#if defined(CHARGEBYTE_EVEREST_CORE_MODERN_API)
                {types::system::FirmwareUpdateStatusEnum::Installed, std::stoi(request_id), std::nullopt});
#else
                {types::system::FirmwareUpdateStatusEnum::Installed, std::stoi(request_id)});
#endif
            EVLOG_info << "Firmware update was successful (id: " << request_id << ")";
        } else {
            this->publish_firmware_update_status(
#if defined(CHARGEBYTE_EVEREST_CORE_MODERN_API)
                {types::system::FirmwareUpdateStatusEnum::InstallationFailed, std::stoi(request_id), std::nullopt});
#else
                {types::system::FirmwareUpdateStatusEnum::InstallationFailed, std::stoi(request_id)});
#endif
            EVLOG_error << "Firmware update was not successful: expected partition: " << partition
                        << " actual partition: " << get_partition(PartitionType::Active);
        }
        fs::remove(MARKER_FILE_PATH);
    }
}

void systemImpl::setSystemTime(const std::chrono::time_point<date::utc_clock>& timepoint) {
    // we ignore:
    // - enabling or checking of NTP support
    // - checking the time difference
    // we do only:
    // - set the system time with the simplest and most straight-forward method
    //   (SDBus)
    // - throw on errors
    __attribute__((cleanup(sd_bus_error_free))) sd_bus_error sd_error = SD_BUS_ERROR_NULL;
    __attribute__((cleanup(sd_bus_flush_close_unrefp))) sd_bus* bus = NULL;
    const char* bus_timedate_destination = "org.freedesktop.timedate1";
    const char* bus_timedate_path = "/org/freedesktop/timedate1";
    const char* bus_timedate_interface = "org.freedesktop.timedate1";
    int rv;

    // date::utc_clock takes leap seconds into consideration, the SDBus system clock does not;
    // so convert to eliminate the 28 seconds difference
    const auto timepoint_sys_clock = date::clock_cast<std::chrono::system_clock>(timepoint);
    const auto timepoint_sys_clock_us = std::chrono::time_point_cast<std::chrono::microseconds>(timepoint_sys_clock);
    // the integer value SDBus requires
    const int64_t usec_utc_sys = timepoint_sys_clock_us.time_since_epoch().count();

    rv = sd_bus_default_system(&bus);
    if (rv < 0) {
        throw std::system_error(errno, std::generic_category(), "Could not initialize SDBus");
    }

    const char* sb_bus_types = "xbb"; // int64_t, boolean, boolean
    constexpr bool relative = false;
    constexpr bool interactive = false;
    sd_bus_call_method(bus, bus_timedate_destination, bus_timedate_path, bus_timedate_interface, "SetTime", &sd_error,
                       NULL, sb_bus_types, usec_utc_sys, relative, interactive);

    if (sd_bus_error_is_set(&sd_error)) {
        int sd_errno = sd_bus_error_get_errno(&sd_error);
        // EALREADY means the time is already in sync (from another source)
        // let's not flood the logs with warnings about this
        if (sd_errno != EALREADY) {
            std::stringstream ss;
            ss << "SDBus operation returned an error named '" << sd_error.name << "', message: '" << sd_error.message
               << "'";
            throw std::system_error(sd_errno, std::generic_category(), ss.str());
        }
    }
}

void systemImpl::standard_firmware_update(const types::system::FirmwareUpdateRequest& firmware_update_request) {

    this->standard_firmware_update_running = true;
    EVLOG_info << "Starting firmware update";
    // create temporary file
    const auto date_time = Everest::Date::to_rfc3339(date::utc_clock::now());

    // Note: we don't download to /tmp as in vanilla everest since our download sizes
    // might be larger than available RAM;
    // we use a fixed path for now so that we can ensure a cleanup...
    const auto firmware_file_path = fs::path("/srv/firmware-update.image");
    const auto constants = this->scripts_path / CONSTANTS;

    // ...here by deleting a possibly existing, older file
    if (fs::exists(firmware_file_path)) {
        fs::remove(firmware_file_path);
    }

    this->update_firmware_thread = std::thread([this, firmware_update_request, firmware_file_path, constants]() {
        const auto firmware_updater = this->scripts_path / FIRMWARE_UPDATER;

        const std::vector<std::string> args = {constants.string(), firmware_update_request.location,
                                               firmware_file_path.string()};
        int32_t retries = 0;
        const auto total_retries = firmware_update_request.retries.value_or(this->mod->config.default_retries);
        const auto retry_interval =
            firmware_update_request.retry_interval_s.value_or(this->mod->config.default_retry_interval);

        auto firmware_status_enum = types::system::FirmwareUpdateStatusEnum::DownloadFailed;
        types::system::FirmwareUpdateStatus firmware_status;
        firmware_status.request_id = firmware_update_request.request_id;
        firmware_status.firmware_update_status = firmware_status_enum;

        const std::string partition = get_partition(PartitionType::Inactive);
        // write a flag/marker file which gets copied to the new installation, which indicates what partition we
        // expect to be on after update
        {
            std::ofstream marker_file(MARKER_FILE_PATH, std::ios::trunc);
            marker_file << partition << "\n" << firmware_status.request_id << std::endl;
        }

        while (firmware_status.firmware_update_status == types::system::FirmwareUpdateStatusEnum::DownloadFailed &&
               retries < total_retries) {
            retries += 1;
            run_application(firmware_updater.string(), args, [this, &firmware_status](const std::string& output_line) {
                EVLOG_info << "Firmware update status: " << output_line;
                firmware_status.firmware_update_status =
                    types::system::string_to_firmware_update_status_enum(output_line);
                this->publish_firmware_update_status(firmware_status);
                return CmdControl::Continue;
            });
            if (firmware_status.firmware_update_status == types::system::FirmwareUpdateStatusEnum::DownloadFailed &&
                retries < total_retries) {
                std::this_thread::sleep_for(std::chrono::seconds(retry_interval));
            }
            if (firmware_status.firmware_update_status == types::system::FirmwareUpdateStatusEnum::Installed and
                !this->mod->r_store.empty()) {
                this->mod->r_store.at(0)->call_store(BOOT_REASON_KEY,
                                                     boot_reason_to_string(types::system::BootReason::FirmwareUpdate));
            }
        }
        this->standard_firmware_update_running = false;
        if (firmware_status.firmware_update_status == types::system::FirmwareUpdateStatusEnum::InstallRebooting) {
            EVLOG_warning << "Firmware update finished successfully. Initiating reboot in 5 seconds";
            std::this_thread::sleep_for(std::chrono::seconds(5));
            EVLOG_info << "Rebooting...";
            run_application("reboot", {});
        } else if ((firmware_status.firmware_update_status ==
                    types::system::FirmwareUpdateStatusEnum::DownloadFailed) ||
                   (firmware_status.firmware_update_status ==
                    types::system::FirmwareUpdateStatusEnum::InstallationFailed)) {
            fs::remove(MARKER_FILE_PATH);
        }
    });
    this->update_firmware_thread.detach();
}

types::system::UpdateFirmwareResponse
systemImpl::handle_standard_firmware_update(const types::system::FirmwareUpdateRequest& firmware_update_request) {

    if (!this->standard_firmware_update_running) {
        if (firmware_update_request.retrieve_timestamp.has_value() &&
            Everest::Date::from_rfc3339(firmware_update_request.retrieve_timestamp.value()) > date::utc_clock::now()) {
            const auto retrieve_timestamp =
                Everest::Date::from_rfc3339(firmware_update_request.retrieve_timestamp.value());
            this->standard_update_firmware_timer.at(
                [this, retrieve_timestamp, firmware_update_request]() {
                    this->standard_firmware_update(firmware_update_request);
                },
                retrieve_timestamp);
            EVLOG_info << "Download for firmware scheduled for: " << Everest::Date::to_rfc3339(retrieve_timestamp);
        } else {
            // start download immediately
            this->update_firmware_thread = std::thread(
                [this, firmware_update_request]() { this->standard_firmware_update(firmware_update_request); });
            this->update_firmware_thread.detach();
        }
        return types::system::UpdateFirmwareResponse::Accepted;
    } else {
        EVLOG_info << "Not starting firmware update because firmware update process already running";
        return types::system::UpdateFirmwareResponse::Rejected;
    }
}

types::system::UpdateFirmwareResponse
systemImpl::handle_signed_fimware_update(const types::system::FirmwareUpdateRequest& firmware_update_request) {

    if (!firmware_update_request.signing_certificate.has_value()) {
        EVLOG_warning << "Signing certificate is missing in FirmwareUpdateRequest";
        return types::system::UpdateFirmwareResponse::Rejected;
    }
    if (!firmware_update_request.signature.has_value()) {
        EVLOG_warning << "Signature is missing in FirmwareUpdateRequest";
        return types::system::UpdateFirmwareResponse::Rejected;
    }

    EVLOG_info << "Executing signed firmware update download callback";

    if (firmware_update_request.retrieve_timestamp.has_value() &&
        Everest::Date::from_rfc3339(firmware_update_request.retrieve_timestamp.value()) > date::utc_clock::now()) {
        const auto retrieve_timestamp = Everest::Date::from_rfc3339(firmware_update_request.retrieve_timestamp.value());
        this->signed_firmware_update_download_timer.at(
            [this, retrieve_timestamp, firmware_update_request]() {
                this->download_signed_firmware(firmware_update_request);
            },
            retrieve_timestamp);
        EVLOG_info << "Download for firmware scheduled for: " << Everest::Date::to_rfc3339(retrieve_timestamp);
        types::system::FirmwareUpdateStatus firmware_update_status;
        firmware_update_status.request_id = firmware_update_request.request_id;
        firmware_update_status.firmware_update_status = types::system::FirmwareUpdateStatusEnum::DownloadScheduled;
        this->publish_firmware_update_status(firmware_update_status);
    } else {
        // start download immediately
        this->update_firmware_thread =
            std::thread([this, firmware_update_request]() { this->download_signed_firmware(firmware_update_request); });
        this->update_firmware_thread.detach();
    }

    if (this->firmware_download_running) {
        return types::system::UpdateFirmwareResponse::AcceptedCanceled;
    } else if (this->firmware_installation_running) {
        return types::system::UpdateFirmwareResponse::Rejected;
    } else {
        return types::system::UpdateFirmwareResponse::Accepted;
    }
}

void systemImpl::download_signed_firmware(const types::system::FirmwareUpdateRequest& firmware_update_request) {

    if (!firmware_update_request.signing_certificate.has_value()) {
        EVLOG_warning << "Signing certificate is missing in FirmwareUpdateRequest";
        this->publish_firmware_update_status(
#if defined(CHARGEBYTE_EVEREST_CORE_MODERN_API)
            {types::system::FirmwareUpdateStatusEnum::DownloadFailed, firmware_update_request.request_id, std::nullopt});
#else
            {types::system::FirmwareUpdateStatusEnum::DownloadFailed, firmware_update_request.request_id});
#endif
        return;
    }
    if (!firmware_update_request.signature.has_value()) {
        EVLOG_warning << "Signature is missing in FirmwareUpdateRequest";
        this->publish_firmware_update_status(
#if defined(CHARGEBYTE_EVEREST_CORE_MODERN_API)
            {types::system::FirmwareUpdateStatusEnum::DownloadFailed, firmware_update_request.request_id, std::nullopt});
#else
            {types::system::FirmwareUpdateStatusEnum::DownloadFailed, firmware_update_request.request_id});
#endif
        return;
    }

    if (this->firmware_download_running) {
        EVLOG_info
            << "Received Firmware update request and firmware update already running - cancelling firmware update";
        this->interrupt_firmware_download.exchange(true);
        EVLOG_info << "Waiting for other firmware download to finish...";
        std::unique_lock<std::mutex> lk(this->firmware_update_mutex);
        this->firmware_update_cv.wait(lk, [this]() { return !this->firmware_download_running; });
        EVLOG_info << "Previous Firmware download finished!";
    }

    std::lock_guard<std::mutex> lg(this->firmware_update_mutex);
    EVLOG_info << "Starting Firmware update";
    this->interrupt_firmware_download.exchange(false);
    this->firmware_download_running = true;

    // // create temporary file
    const auto date_time = Everest::Date::to_rfc3339(date::utc_clock::now());
    const auto firmware_file_path = fs::path("/srv/firmware-update.image");

    // ...here by deleting a possibly existing, older file
    if (fs::exists(firmware_file_path)) {
        fs::remove(firmware_file_path);
    }

    const auto firmware_downloader = this->scripts_path / SIGNED_FIRMWARE_DOWNLOADER;
    const auto constants = this->scripts_path / CONSTANTS;

    const std::vector<std::string> download_args = {
        constants.string(), firmware_update_request.location, firmware_file_path.string(),
        firmware_update_request.signature.value(), firmware_update_request.signing_certificate.value()};
    int32_t retries = 0;
    const auto total_retries = firmware_update_request.retries.value_or(this->mod->config.default_retries);
    const auto retry_interval =
        firmware_update_request.retry_interval_s.value_or(this->mod->config.default_retry_interval);

    auto firmware_status_enum = types::system::FirmwareUpdateStatusEnum::DownloadFailed;
    types::system::FirmwareUpdateStatus firmware_status;
    firmware_status.request_id = firmware_update_request.request_id;
    firmware_status.firmware_update_status = firmware_status_enum;

    while (firmware_status.firmware_update_status == types::system::FirmwareUpdateStatusEnum::DownloadFailed &&
           retries < total_retries && !this->interrupt_firmware_download) {
        run_application(
            firmware_downloader.string(), download_args, [this, &firmware_status](const std::string& output_line) {
                firmware_status.firmware_update_status =
                    types::system::string_to_firmware_update_status_enum(output_line);
                this->publish_firmware_update_status(firmware_status);
                if (this->interrupt_firmware_download) {
                    EVLOG_info << "Updating firmware was interrupted, terminating firmware update script, requestId: "
                               << firmware_status.request_id;
                    return CmdControl::Terminate;
                }
                return CmdControl::Continue;
            });
        retries += 1;
        if (firmware_status.firmware_update_status == types::system::FirmwareUpdateStatusEnum::DownloadFailed &&
            retries < total_retries) {
            std::this_thread::sleep_for(std::chrono::seconds(retry_interval));
        }
    }
    if (firmware_status.firmware_update_status == types::system::FirmwareUpdateStatusEnum::SignatureVerified) {
        this->initialize_firmware_installation(firmware_update_request, firmware_file_path);
    }

    this->firmware_download_running = false;
    this->firmware_update_cv.notify_one();
    EVLOG_info << "Firmware update thread finished";
}

void systemImpl::initialize_firmware_installation(const types::system::FirmwareUpdateRequest& firmware_update_request,
                                                  const fs::path& firmware_file_path) {
    if (firmware_update_request.install_timestamp.has_value() &&
        Everest::Date::from_rfc3339(firmware_update_request.install_timestamp.value()) > date::utc_clock::now()) {
        const auto install_timestamp = Everest::Date::from_rfc3339(firmware_update_request.install_timestamp.value());
        this->signed_firmware_update_install_timer.at(
            [this, firmware_update_request, firmware_file_path]() {
                this->install_signed_firmware(firmware_update_request, firmware_file_path);
            },
            install_timestamp);
        EVLOG_info << "Installation for firmware scheduled for: " << Everest::Date::to_rfc3339(install_timestamp);
        types::system::FirmwareUpdateStatus firmware_update_status;
        firmware_update_status.request_id = firmware_update_request.request_id;
        firmware_update_status.firmware_update_status = types::system::FirmwareUpdateStatusEnum::InstallScheduled;
        this->publish_firmware_update_status(firmware_update_status);
    } else {
        // start installation immediately
        this->update_firmware_thread = std::thread([this, firmware_update_request, firmware_file_path]() {
            this->install_signed_firmware(firmware_update_request, firmware_file_path);
        });
        this->update_firmware_thread.detach();
    }
}

void systemImpl::install_signed_firmware(const types::system::FirmwareUpdateRequest& firmware_update_request,
                                         const fs::path& firmware_file_path) {
    auto firmware_status_enum = types::system::FirmwareUpdateStatusEnum::Installing;
    types::system::FirmwareUpdateStatus firmware_status;
    firmware_status.request_id = firmware_update_request.request_id;
    firmware_status.firmware_update_status = firmware_status_enum;

    const std::string partition = get_partition(PartitionType::Inactive);
    // write a flag/marker file which gets copied to the new installation, which indicates what partition we
    // expect to be on after update
    {
        std::ofstream marker_file(MARKER_FILE_PATH, std::ios::trunc);
        marker_file << partition << "\n" << firmware_status.request_id << std::endl;
    }

    if (!this->firmware_installation_running) {
        this->firmware_installation_running = true;
        const auto firmware_installer = this->scripts_path / SIGNED_FIRMWARE_INSTALLER;
        const auto constants = this->scripts_path / CONSTANTS;
        const std::vector<std::string> install_args = {constants.string(), firmware_file_path.string()};
        run_application(firmware_installer.string(), install_args,
                        [this, &firmware_status](const std::string& output_line) {
                            firmware_status.firmware_update_status =
                                types::system::string_to_firmware_update_status_enum(output_line);
                            this->publish_firmware_update_status(firmware_status);
                            return CmdControl::Continue;
                        });
        if (firmware_status.firmware_update_status == types::system::FirmwareUpdateStatusEnum::Installed) {
            if (!this->mod->r_store.empty()) {
                this->mod->r_store.at(0)->call_store(BOOT_REASON_KEY,
                                                     boot_reason_to_string(types::system::BootReason::FirmwareUpdate));
            }

            auto reset_type = types::system::ResetType::Hard;
            bool firmware_installation_running_copy = this->firmware_installation_running;
            this->handle_reset(reset_type, firmware_installation_running_copy);
        }
    } else {
        firmware_status.firmware_update_status = types::system::FirmwareUpdateStatusEnum::InstallationFailed;
        this->publish_firmware_update_status(firmware_status);
    }

    this->firmware_installation_running = false;
    if (firmware_status.firmware_update_status == types::system::FirmwareUpdateStatusEnum::InstallRebooting) {
        EVLOG_warning << "Secure firmware update finished successfully. Initiating reboot in 5 seconds";
        std::this_thread::sleep_for(std::chrono::seconds(5));
        EVLOG_info << "Rebooting...";
        run_application("reboot", {});
    } else if (firmware_status.firmware_update_status == types::system::FirmwareUpdateStatusEnum::InstallationFailed) {
        fs::remove(MARKER_FILE_PATH);
    }
}

types::system::UpdateFirmwareResponse
systemImpl::handle_update_firmware(types::system::FirmwareUpdateRequest& firmware_update_request) {
    if (firmware_update_request.request_id == -1) {
        return this->handle_standard_firmware_update(firmware_update_request);
    } else {
        return this->handle_signed_fimware_update(firmware_update_request);
    }
};

void systemImpl::handle_allow_firmware_installation() {
    // TODO: implement me
}

static std::string escape_single_quotes(const std::string& str) {
    std::stringstream ss;

    for (const char& ch : str) {
        if (ch == '\'') {
            ss << R"('"'"')";
        } else {
            ss << ch;
        }
    }

    return ss.str();
}

static bool build_upload_logs(const std::string& targetFile) {
    std::stringstream ss;
    std::string command;
    int i, rv;

    // Start new file
    ss << "echo \"\" > " << diagnostic_files[0];

    rv = std::system(ss.str().c_str());
    if (rv) {
        EVLOG_error << "echo (starting a new file) returned: rv = " << rv;
    }

    for (i = 0; diagnostic_commands[i]; i++) {

        // Generate header with command description
        ss.str("");
        ss << "echo '" << escape_single_quotes(std::string(diagnostic_commands[i])) << "' >> " << diagnostic_files[0];

        rv = std::system(ss.str().c_str());
        if (rv) {
            EVLOG_error << "echo (generating command description) returned: rv = " << rv;
        }

        // Append command output
        ss.str("");
        ss << diagnostic_commands[i] << " >> " << diagnostic_files[0] << " 2>&1";
        command = ss.str();

        rv = std::system(command.c_str());
        if (rv) {
            EVLOG_error << "command \"" << diagnostic_commands[i] << "\" returned: rv = " << rv;
        }

        // Append empty line
        ss.str("");
        ss << "echo \"\" >> " << diagnostic_files[0];

        rv = std::system(ss.str().c_str());
        if (rv) {
            EVLOG_error << "echo (appending a new line) returned: rv = " << rv;
        }
    }

    // This doesn't work with busybox tar
    ss.str("");
    ss << "tar -c -h --ignore-failed-read -z";
    ss << " -f " << targetFile << " --";

    for (i = 0; diagnostic_files[i]; i++) {
        ss << " " << diagnostic_files[i];
    }

    rv = std::system(ss.str().c_str());
    if (rv) {
        EVLOG_error << "tar returned: rv = " << rv;
    }

    fs::remove(diagnostic_files[0]);

    return rv == 0;
}

std::string systemImpl::create_logs_filename(const std::string& type) {
    auto now = std::chrono::system_clock::now();
    std::time_t t = std::chrono::system_clock::to_time_t(now);

    std::tm tm {};
    localtime_r(&t, &tm);

    std::ostringstream oss;
    oss << std::put_time(&tm, "%Y-%m-%dT%H-%M-%SZ");

    return type + "_" + oss.str() + ".tar.gz";
}

types::system::UploadLogsResponse
systemImpl::handle_upload_logs(types::system::UploadLogsRequest& upload_logs_request) {

    types::system::UploadLogsResponse response;

    if (this->log_upload_running) {
        response.upload_logs_status = types::system::UploadLogsStatus::AcceptedCanceled;
    } else {
        response.upload_logs_status = types::system::UploadLogsStatus::Accepted;
    }

    const auto diagnostics_file_name = this->create_logs_filename(upload_logs_request.type.value_or("diagnostics"));
    const auto diagnostics_file_path = fs::temp_directory_path() / diagnostics_file_name;
    EVLOG_info << "Diagnostics file: " << diagnostics_file_path;

    response.file_name = diagnostics_file_name;

    if (!build_upload_logs(diagnostics_file_path.string())) {
        response.upload_logs_status = types::system::UploadLogsStatus::Rejected;
        return response;
    }

    this->upload_logs_thread = std::thread([this, upload_logs_request, diagnostics_file_name, diagnostics_file_path]() {
        if (this->log_upload_running) {
            EVLOG_info << "Received Log upload request and log upload already running - cancelling current upload";
            this->interrupt_log_upload = true;
            EVLOG_info << "Waiting for other log upload to finish...";
            std::unique_lock<std::mutex> lk(this->log_upload_mutex);
            this->log_upload_cv.wait(lk, [this]() { return !this->log_upload_running; });
            EVLOG_info << "Previous Log upload finished!";
        }

        std::lock_guard<std::mutex> lg(this->log_upload_mutex);
        EVLOG_info << "Starting upload of log file";
        this->interrupt_log_upload = false;
        this->log_upload_running = true;
        const auto diagnostics_uploader = this->scripts_path / DIAGNOSTICS_UPLOADER;
        const auto constants = this->scripts_path / CONSTANTS;
        std::string location = upload_logs_request.location;
        if (not location.empty() and location.back() != '/') {
            location += '/';
        }

        std::vector<std::string> args = {constants.string(), location, diagnostics_file_name,
                                         diagnostics_file_path.string()};
        bool uploaded = false;
        int32_t retries = 0;
        const auto total_retries = upload_logs_request.retries.value_or(this->mod->config.default_retries);
        const auto retry_interval =
            upload_logs_request.retry_interval_s.value_or(this->mod->config.default_retry_interval);

        types::system::LogStatus log_status;
        while (!uploaded && retries < total_retries && !this->interrupt_log_upload) {
            retries += 1;
            log_status.request_id = upload_logs_request.request_id.value_or(-1);
            run_application(diagnostics_uploader.string(), args, [this, &log_status](const std::string& output_line) {
                if (output_line == "Uploaded") {
                    log_status.log_status = types::system::string_to_log_status_enum(output_line);
                } else if (output_line == "UploadFailure" || output_line == "PermissionDenied" ||
                           output_line == "BadMessage" || output_line == "NotSupportedOperation") {
                    log_status.log_status = types::system::LogStatusEnum::UploadFailure;
                } else {
                    log_status.log_status = types::system::LogStatusEnum::Uploading;
                }
                EVLOG_info << "Log upload status: " << output_line;
                this->publish_log_status(log_status);
                if (this->interrupt_log_upload) {
                    return CmdControl::Terminate;
                }
                return CmdControl::Continue;
            });
            if (this->interrupt_log_upload) {
                EVLOG_info << "Uploading Logs was interrupted, terminating upload script, requestId: "
                           << log_status.request_id;
                // N01.FR.20
                log_status.log_status = types::system::LogStatusEnum::AcceptedCanceled;
                this->publish_log_status(log_status);
            } else if (log_status.log_status != types::system::LogStatusEnum::Uploaded && retries < total_retries) {
                // command finished, but neither interrupted nor uploaded
                std::this_thread::sleep_for(std::chrono::seconds(retry_interval));
            } else {
                uploaded = true;
            }
        }
        this->log_upload_running = false;
        this->log_upload_cv.notify_one();
        EVLOG_info << "Log upload thread finished";
        fs::remove(diagnostics_file_path);
    });
    this->upload_logs_thread.detach();

    return response;
};

bool systemImpl::handle_is_reset_allowed(types::system::ResetType& type) {
    // Right now we dont want to reject a reset ever
    (void)type;
    return true;
}

void systemImpl::handle_reset(types::system::ResetType& type, bool& scheduled) {
    // let the actual work be done by a worker thread, which can also delay it
    // a little bit (if configured) to allow e.g. clean shutdown of communication
    // channels in parallel when this call returns
    std::thread([this, type, scheduled] {
        EVLOG_info << "Reset request received: " << type << ", " << (scheduled ? "" : "not ") << "scheduled";
        if (!this->mod->r_store.empty() and !this->mod->r_store.at(0)->call_exists(BOOT_REASON_KEY)) {
            this->mod->r_store.at(0)->call_store(BOOT_REASON_KEY,
                                                 boot_reason_to_string(types::system::BootReason::RemoteReset));
        }

        std::this_thread::sleep_for(std::chrono::seconds(this->mod->config.reset_delay));

        if (type == types::system::ResetType::Soft) {
            EVLOG_info << "Performing soft reset now.";
            kill(getpid(), SIGTERM);
        } else {
            EVLOG_info << "Performing hard reset. Rebooting...";
            run_application("reboot", {});
        }
    }).detach();
}

bool systemImpl::handle_set_system_time(std::string& timestamp) {
    const auto timepoint = Everest::Date::from_rfc3339(timestamp);
    // do not adjust small differences
    const std::chrono::milliseconds sys_clock_diff =
        std::chrono::duration_cast<std::chrono::milliseconds>(timepoint - date::utc_clock::now());

    const std::chrono::milliseconds min_clock_deviation =
        std::chrono::milliseconds(this->mod->config.min_time_deviation);

    if (std::chrono::abs(sys_clock_diff) < min_clock_deviation) {
        EVLOG_debug << "Skipped setting system time to: " << timestamp
                    << ", difference is: " << std::to_string(sys_clock_diff.count()) << " ms";
        return true;
    }

    EVLOG_debug << "Setting system time to: " << timestamp;

    // pass time to system
    try {
        this->setSystemTime(timepoint);
    } catch (const std::system_error& e) {
        EVLOG_error << "System error setting time: [" << e.code() << "] " << e.what();
        return false;
    }

    return true;
};

types::system::BootReason systemImpl::handle_get_boot_reason() {
    if (this->mod->r_store.empty()) {
        // use our own rauc-based boot reason
        return this->boot_reason;
    }
    auto reason_variant = this->mod->r_store.at(0)->call_load(BOOT_REASON_KEY);
    auto* reason = std::get_if<std::string>(&reason_variant);
    auto final_reason {this->boot_reason}; // fallback: rauc-based
    if (reason != nullptr) {
        final_reason = types::system::string_to_boot_reason(*reason);
    }
    this->mod->r_store.at(0)->call_delete(BOOT_REASON_KEY);
    return final_reason;
}

#if defined(CHARGEBYTE_EVEREST_CORE_MODERN_API)
types::network::ConfigureNetworkResponse
systemImpl::handle_configure_network(types::network::ConfigureNetworkRequest& request) {
    (void)request;
    types::network::ConfigureNetworkResponse response;
    response.status = types::network::ConfigureNetworkStatusEnum::NotSupported;
    return response;
}
#endif

} // namespace main
} // namespace module
