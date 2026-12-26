#include "lemlib/logger/logger.hpp"
// LemLib's logger, silenced.
namespace lemlib {
BaseSink::BaseSink(std::initializer_list<std::shared_ptr<BaseSink>>) {}
void BaseSink::sendMessage(const Message&) {}
fmt::dynamic_format_arg_store<fmt::format_context> BaseSink::getExtraFormattingArgs(const Message&) { return {}; }
std::string format_as(Level) { return ""; }
InfoSink::InfoSink() {}
void InfoSink::sendMessage(const Message&) {}
std::shared_ptr<InfoSink> infoSink() {
    static auto sink = std::make_shared<InfoSink>();
    return sink;
}
} // namespace lemlib
