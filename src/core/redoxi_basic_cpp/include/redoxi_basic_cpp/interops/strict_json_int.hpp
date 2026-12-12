#pragma once

#include <charconv>

#include <json_struct/json_struct.h>

namespace redoxi_works
{

/** @brief JSON integer that requires a number token, with bounds enforced during parsing. */
template <int Minimum, int Maximum>
struct StrictJsonInt {
    int value{Minimum};
};

} // namespace redoxi_works

namespace JS
{

template <int Minimum, int Maximum>
struct TypeHandler<redoxi_works::StrictJsonInt<Minimum, Maximum>> {
    using Value = redoxi_works::StrictJsonInt<Minimum, Maximum>;

    static Error to(Value &target, ParseContext &context)
    {
        if (context.token.value_type != Type::Number) {
            return Error::FailedToParseInt;
        }
        const auto *begin = context.token.value.data;
        const auto *end = begin + context.token.value.size;
        int value{};
        const auto result = std::from_chars(begin, end, value);
        if (result.ec != std::errc{} || result.ptr != end || value < Minimum || value > Maximum) {
            return Error::FailedToParseInt;
        }
        target.value = value;
        return Error::NoError;
    }

    static void from(const Value &source, Token &token, Serializer &serializer)
    {
        TypeHandler<int>::from(source.value, token, serializer);
    }
};

} // namespace JS
