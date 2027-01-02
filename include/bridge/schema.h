#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <type_traits>

namespace bridge::detail {

constexpr std::size_t name_limit = 63;

constexpr bool valid_name(const char *name) {
    if (!name || !*name) return false;
    for (std::size_t i = 0; name[i]; ++i) {
        const char c = name[i];
        if (i >= name_limit) return false;
        if (('a' <= c && c <= 'z') || ('A' <= c && c <= 'Z') || ('0' <= c && c <= '9') ||
            c == '.' || c == '_' || c == '-') continue;
        return false;
    }
    return true;
}

struct field_t {
    const char *name;
    uint16_t offset, count;
    uint8_t type, width;
};

template <class T>
consteval uint8_t type_id() {
    if constexpr (std::is_same_v<T, uint8_t> || std::is_same_v<T, char>) return 1;
    if constexpr (std::is_same_v<T, int8_t>) return 2;
    if constexpr (std::is_same_v<T, uint16_t>) return 3;
    if constexpr (std::is_same_v<T, int16_t>) return 4;
    if constexpr (std::is_same_v<T, uint32_t>) return 5;
    if constexpr (std::is_same_v<T, int32_t>) return 6;
    if constexpr (std::is_same_v<T, uint64_t>) return 7;
    if constexpr (std::is_same_v<T, int64_t>) return 8;
    if constexpr (std::is_same_v<T, float> && sizeof(T) == 4 && std::numeric_limits<T>::is_iec559)
        return 9;
    if constexpr (std::is_same_v<T, double> && sizeof(T) == 8 && std::numeric_limits<T>::is_iec559)
        return 10;
    return 0;
}

template <class T>
consteval field_t field(const char *name, uint16_t offset) {
    using element = std::remove_cv_t<std::remove_extent_t<T>>;
    static_assert(std::rank_v<T> <= 1 && type_id<element>(), "unsupported Bridge field type");
    return {name, offset, sizeof(T) / sizeof(element), type_id<element>(), sizeof(element)};
}

template <class T>
consteval bool valid_fields(std::span<const field_t> fields) {
    if (fields.size() > 255) return false;
    bool used[sizeof(T)]{};
    for (const auto &f : fields) {
        const std::size_t end = f.offset + f.count * f.width;
        if (!valid_name(f.name) || !f.count || end > sizeof(T)) return false;
        for (auto prev = fields.data(); prev != &f; ++prev) {
            if (__builtin_strcmp(prev->name, f.name) == 0) return false;
        }
        for (std::size_t i = f.offset; i < end; ++i) {
            if (used[i]) return false;
            used[i] = true;
        }
    }
    return true;
}

template <class T>
consteval std::span<const field_t> schema() {
    if constexpr (requires { tr_bridge_schema(std::type_identity<T>{}); }) {
        static constexpr auto fields = tr_bridge_schema(std::type_identity<T>{});
        return fields;
    }
    return {};
}

}

// 仅 (成员, "别名") 会展开 TR_BRIDGE_ALIAS，将成员和别名插到默认的成员、名称之前。
#define TR_BRIDGE_ALIAS(member, name) , member, name
#define TR_BRIDGE_PARSE_FIELD(...) TR_BRIDGE_MAKE_FIELD(__VA_ARGS__)
#define TR_BRIDGE_MAKE_FIELD(type, ignored, member, name, ...) \
    ::bridge::detail::field<decltype(type::member)>(name, offsetof(type, member))

// 每轮展开一个成员，最多 255 个。延迟展开下一次调用，避免宏自引用被抑制。
#define TR_BRIDGE_EXPAND(...) __VA_ARGS__
#define TR_BRIDGE_EXPAND4(...) TR_BRIDGE_EXPAND(TR_BRIDGE_EXPAND(TR_BRIDGE_EXPAND(TR_BRIDGE_EXPAND(__VA_ARGS__))))
#define TR_BRIDGE_EXPAND16(...) TR_BRIDGE_EXPAND4(TR_BRIDGE_EXPAND4(TR_BRIDGE_EXPAND4(TR_BRIDGE_EXPAND4(__VA_ARGS__))))
#define TR_BRIDGE_EXPAND64(...) TR_BRIDGE_EXPAND16(TR_BRIDGE_EXPAND16(TR_BRIDGE_EXPAND16(TR_BRIDGE_EXPAND16(__VA_ARGS__))))
#define TR_BRIDGE_EXPAND256(...) TR_BRIDGE_EXPAND64(TR_BRIDGE_EXPAND64(TR_BRIDGE_EXPAND64(TR_BRIDGE_EXPAND64(__VA_ARGS__))))
#define TR_BRIDGE_PARENS ()
#define TR_BRIDGE_NEXT() TR_BRIDGE_FIELD
#define TR_BRIDGE_FIELD(type, member, ...) \
    TR_BRIDGE_PARSE_FIELD(type, TR_BRIDGE_ALIAS member, member, #member) \
    __VA_OPT__(, TR_BRIDGE_NEXT TR_BRIDGE_PARENS (type, __VA_ARGS__))

// 在类型所在的命名空间中声明，放在首次定义通道之前。
#define TR_SCHEMA(type, ...) \
    consteval auto tr_bridge_schema(::std::type_identity<type>) { \
        constexpr auto fields = ::std::array{TR_BRIDGE_EXPAND256(TR_BRIDGE_FIELD(type, __VA_ARGS__))}; \
        static_assert(::bridge::detail::valid_fields<type>(fields), "invalid Bridge schema"); \
        return fields; \
    }
