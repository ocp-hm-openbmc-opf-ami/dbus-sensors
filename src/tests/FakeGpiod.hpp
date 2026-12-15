#pragma once

// Test-only replacement for the libgpiod v1 C API entry points used by
// libgpiodcxx. The C++ wrapper calls these through the dynamic symbol table,
// so definitions in the test executable take precedence over the shared
// library. Lines are named virtual pins held in memory; edge events are
// delivered through a pipe so the line descriptor is pollable.
//
// Include this header from exactly one translation unit per test executable.

#include <fcntl.h>
#include <gpiod.h>
#include <unistd.h>

#include <cerrno>
#include <map>
#include <memory>
#include <string>

namespace fake_gpiod
{

struct Line
{
    int value = 0;
    bool failRequest = false;
    bool failEventFd = false;
    bool requested = false;
    int requestCount = 0;
    int pipeFds[2] = {-1, -1};

    ~Line()
    {
        for (int fd : pipeFds)
        {
            if (fd >= 0)
            {
                ::close(fd);
            }
        }
    }
};

inline std::map<std::string, std::unique_ptr<Line>>& lines()
{
    static std::map<std::string, std::unique_ptr<Line>> all;
    return all;
}

inline Line& add(const std::string& name, int value = 0)
{
    auto& slot = lines()[name];
    slot = std::make_unique<Line>();
    slot->value = value;
    return *slot;
}

inline void clear()
{
    lines().clear();
}

// Changes a pin and signals an edge event.
inline void set(const std::string& name, int value)
{
    auto it = lines().find(name);
    if (it == lines().end())
    {
        return;
    }
    it->second->value = value;
    if (it->second->pipeFds[1] >= 0)
    {
        const char byte = 1;
        (void)!::write(it->second->pipeFds[1], &byte, 1);
    }
}

inline Line* lookup(const gpiod_line* line)
{
    return reinterpret_cast<Line*>(const_cast<gpiod_line*>(line));
}

} // namespace fake_gpiod

namespace fake_gpiod
{
// One fake chip is delivered per iteration.
inline bool& chipDelivered()
{
    static bool delivered = false;
    return delivered;
}
} // namespace fake_gpiod

extern "C"
{
struct gpiod_chip_iter* gpiod_chip_iter_new(void)
{
    static int token;
    fake_gpiod::chipDelivered() = false;
    return reinterpret_cast<struct gpiod_chip_iter*>(&token);
}

struct gpiod_chip* gpiod_chip_iter_next_noclose(
    struct gpiod_chip_iter* /*iter*/)
{
    static int chipToken;
    if (fake_gpiod::chipDelivered())
    {
        return nullptr;
    }
    fake_gpiod::chipDelivered() = true;
    return reinterpret_cast<struct gpiod_chip*>(&chipToken);
}

void gpiod_chip_iter_free_noclose(struct gpiod_chip_iter* /*iter*/) {}

void gpiod_chip_iter_free(struct gpiod_chip_iter* /*iter*/) {}

void gpiod_chip_close(struct gpiod_chip* /*chip*/) {}

struct gpiod_chip* gpiod_line_get_chip(struct gpiod_line* /*line*/)
{
    static int chipToken;
    return reinterpret_cast<struct gpiod_chip*>(&chipToken);
}

struct gpiod_line* gpiod_chip_find_line(struct gpiod_chip* /*chip*/,
                                        const char* name)
{
    auto it = fake_gpiod::lines().find(name);
    if (it == fake_gpiod::lines().end())
    {
        errno = ENOENT;
        return nullptr;
    }
    return reinterpret_cast<struct gpiod_line*>(it->second.get());
}

int gpiod_line_request(struct gpiod_line* line,
                       const struct gpiod_line_request_config* /*config*/,
                       int defaultValue)
{
    auto* l = fake_gpiod::lookup(line);
    if (l->failRequest)
    {
        errno = EBUSY;
        return -1;
    }
    l->requested = true;
    ++l->requestCount;
    l->value = defaultValue != 0 ? defaultValue : l->value;
    return 0;
}

void gpiod_line_release(struct gpiod_line* line)
{
    fake_gpiod::lookup(line)->requested = false;
}

bool gpiod_line_is_requested(struct gpiod_line* line)
{
    return fake_gpiod::lookup(line)->requested;
}

int gpiod_line_get_value(struct gpiod_line* line)
{
    return fake_gpiod::lookup(line)->value;
}

int gpiod_line_set_value(struct gpiod_line* line, int value)
{
    fake_gpiod::lookup(line)->value = value;
    return 0;
}

int gpiod_line_event_get_fd(struct gpiod_line* line)
{
    auto* l = fake_gpiod::lookup(line);
    if (l->failEventFd)
    {
        errno = ENOSYS;
        return -1;
    }
    if (l->pipeFds[0] < 0 && ::pipe2(l->pipeFds, O_NONBLOCK | O_CLOEXEC) != 0)
    {
        return -1;
    }
    // The caller owns (and closes) the descriptor it is given.
    return ::dup(l->pipeFds[0]);
}

int gpiod_line_event_read(struct gpiod_line* line,
                          struct gpiod_line_event* event)
{
    auto* l = fake_gpiod::lookup(line);
    char byte = 0;
    if (l->pipeFds[0] >= 0)
    {
        (void)!::read(l->pipeFds[0], &byte, 1);
    }
    if (event != nullptr)
    {
        event->event_type = GPIOD_LINE_EVENT_RISING_EDGE;
    }
    return 0;
}

// libgpiodcxx drives single lines through the "bulk" entry points.
int gpiod_line_request_bulk(struct gpiod_line_bulk* bulk,
                            const struct gpiod_line_request_config* config,
                            const int* defaultValues)
{
    for (unsigned int i = 0; i < bulk->num_lines; ++i)
    {
        const int rc =
            gpiod_line_request(bulk->lines[i], config,
                               defaultValues != nullptr ? defaultValues[i] : 0);
        if (rc != 0)
        {
            return rc;
        }
    }
    return 0;
}

void gpiod_line_release_bulk(struct gpiod_line_bulk* bulk)
{
    for (unsigned int i = 0; i < bulk->num_lines; ++i)
    {
        gpiod_line_release(bulk->lines[i]);
    }
}

int gpiod_line_get_value_bulk(struct gpiod_line_bulk* bulk, int* values)
{
    for (unsigned int i = 0; i < bulk->num_lines; ++i)
    {
        values[i] = gpiod_line_get_value(bulk->lines[i]);
    }
    return 0;
}

int gpiod_line_set_value_bulk(struct gpiod_line_bulk* bulk, const int* values)
{
    for (unsigned int i = 0; i < bulk->num_lines; ++i)
    {
        gpiod_line_set_value(bulk->lines[i], values[i]);
    }
    return 0;
}

int gpiod_line_set_direction_input_bulk(struct gpiod_line_bulk* /*bulk*/)
{
    return 0;
}

int gpiod_line_set_direction_output_bulk(struct gpiod_line_bulk* /*bulk*/,
                                         const int* /*values*/)
{
    return 0;
}

int gpiod_line_update(struct gpiod_line* /*line*/)
{
    return 0;
}

const char* gpiod_line_name(struct gpiod_line* /*line*/)
{
    return "fake";
}

unsigned int gpiod_line_offset(struct gpiod_line* /*line*/)
{
    return 0;
}
}
