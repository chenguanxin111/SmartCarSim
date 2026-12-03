#pragma once

#include <cctype>
#include <cstdlib>
#include <map>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

namespace sim {

struct JsonValue;
using JsonArray = std::vector<JsonValue>;
using JsonObject = std::map<std::string, JsonValue>;

struct JsonValue {
    using Storage = std::variant<std::nullptr_t, bool, double, std::string, JsonArray, JsonObject>;
    Storage data{nullptr};

    bool isNull() const { return std::holds_alternative<std::nullptr_t>(data); }
    bool isBool() const { return std::holds_alternative<bool>(data); }
    bool isNumber() const { return std::holds_alternative<double>(data); }
    bool isString() const { return std::holds_alternative<std::string>(data); }
    bool isArray() const { return std::holds_alternative<JsonArray>(data); }
    bool isObject() const { return std::holds_alternative<JsonObject>(data); }

    double asNumber(double fallback = 0.0) const {
        return isNumber() ? std::get<double>(data) : fallback;
    }

    int asInt(int fallback = 0) const {
        return isNumber() ? static_cast<int>(std::get<double>(data)) : fallback;
    }

    bool asBool(bool fallback = false) const {
        return isBool() ? std::get<bool>(data) : fallback;
    }

    std::string asString(const std::string& fallback = "") const {
        return isString() ? std::get<std::string>(data) : fallback;
    }

    const JsonValue* get(const std::string& key) const {
        if (!isObject()) return nullptr;
        const auto& obj = std::get<JsonObject>(data);
        auto it = obj.find(key);
        return (it != obj.end()) ? &it->second : nullptr;
    }

    double getNumber(const std::string& key, double fallback) const {
        const JsonValue* v = get(key);
        return (v && v->isNumber()) ? std::get<double>(v->data) : fallback;
    }

    int getInt(const std::string& key, int fallback) const {
        const JsonValue* v = get(key);
        return (v && v->isNumber()) ? static_cast<int>(std::get<double>(v->data)) : fallback;
    }

    bool getBool(const std::string& key, bool fallback) const {
        const JsonValue* v = get(key);
        return (v && v->isBool()) ? std::get<bool>(v->data) : fallback;
    }
};

class JsonParser {
public:
    explicit JsonParser(const std::string& src) : src_(src), pos_(0) {}

    JsonValue parse() {
        skipWs();
        JsonValue val = parseValue();
        skipWs();
        if (pos_ != src_.size()) {
            throw std::runtime_error("Trailing characters in JSON");
        }
        return val;
    }

private:
    const std::string& src_;
    size_t pos_;

    void skipWs() {
        while (pos_ < src_.size() && std::isspace(static_cast<unsigned char>(src_[pos_]))) {
            ++pos_;
        }
    }

    char peek() const {
        if (pos_ >= src_.size()) throw std::runtime_error("Unexpected end of JSON");
        return src_[pos_];
    }

    char next() {
        char c = peek();
        ++pos_;
        return c;
    }

    void expect(char c) {
        if (next() != c) {
            throw std::runtime_error(std::string("Expected '") + c + "' in JSON");
        }
    }

    JsonValue parseValue() {
        skipWs();
        char c = peek();
        if (c == '{') return parseObject();
        if (c == '[') return parseArray();
        if (c == '"') return JsonValue{parseString()};
        if (c == 't') { matchLiteral("true"); return JsonValue{true}; }
        if (c == 'f') { matchLiteral("false"); return JsonValue{false}; }
        if (c == 'n') { matchLiteral("null"); return JsonValue{nullptr}; }
        if (c == '-' || std::isdigit(static_cast<unsigned char>(c))) return JsonValue{parseNumber()};
        throw std::runtime_error("Invalid token in JSON");
    }

    void matchLiteral(const char* lit) {
        while (*lit) {
            if (pos_ >= src_.size() || src_[pos_] != *lit) {
                throw std::runtime_error("Invalid literal in JSON");
            }
            ++pos_;
            ++lit;
        }
    }

    std::string parseString() {
        expect('"');
        std::string out;
        while (pos_ < src_.size()) {
            char c = next();
            if (c == '"') return out;
            if (c == '\\') {
                char esc = next();
                switch (esc) {
                    case '"': out.push_back('"'); break;
                    case '\\': out.push_back('\\'); break;
                    case '/': out.push_back('/'); break;
                    case 'b': out.push_back('\b'); break;
                    case 'f': out.push_back('\f'); break;
                    case 'n': out.push_back('\n'); break;
                    case 'r': out.push_back('\r'); break;
                    case 't': out.push_back('\t'); break;
                    case 'u': {
                        if (pos_ + 4 > src_.size()) throw std::runtime_error("Invalid \\u escape");
                        unsigned int cp = 0;
                        for (int i = 0; i < 4; ++i) {
                            char h = src_[pos_++];
                            cp <<= 4;
                            if (h >= '0' && h <= '9') cp |= (h - '0');
                            else if (h >= 'a' && h <= 'f') cp |= (h - 'a' + 10);
                            else if (h >= 'A' && h <= 'F') cp |= (h - 'A' + 10);
                            else throw std::runtime_error("Invalid hex in \\u escape");
                        }
                        if (cp < 0x80) {
                            out.push_back(static_cast<char>(cp));
                        } else if (cp < 0x800) {
                            out.push_back(static_cast<char>(0xC0 | (cp >> 6)));
                            out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
                        } else {
                            out.push_back(static_cast<char>(0xE0 | (cp >> 12)));
                            out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
                            out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
                        }
                        break;
                    }
                    default: out.push_back(esc); break;
                }
            } else {
                out.push_back(c);
            }
        }
        throw std::runtime_error("Unterminated string in JSON");
    }

    double parseNumber() {
        const size_t start = pos_;
        if (src_[pos_] == '-') ++pos_;
        if (pos_ >= src_.size() || !std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
            throw std::runtime_error("Invalid number in JSON");
        }
        while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) ++pos_;
        if (pos_ < src_.size() && src_[pos_] == '.') {
            ++pos_;
            if (pos_ >= src_.size() || !std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                throw std::runtime_error("Invalid fraction in JSON");
            }
            while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) ++pos_;
        }
        if (pos_ < src_.size() && (src_[pos_] == 'e' || src_[pos_] == 'E')) {
            ++pos_;
            if (pos_ < src_.size() && (src_[pos_] == '+' || src_[pos_] == '-')) ++pos_;
            if (pos_ >= src_.size() || !std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                throw std::runtime_error("Invalid exponent in JSON");
            }
            while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) ++pos_;
        }
        return std::strtod(src_.substr(start, pos_ - start).c_str(), nullptr);
    }

    JsonValue parseArray() {
        expect('[');
        JsonArray arr;
        skipWs();
        if (peek() == ']') {
            next();
            return JsonValue{std::move(arr)};
        }
        while (true) {
            arr.push_back(parseValue());
            skipWs();
            char c = next();
            if (c == ']') break;
            if (c != ',') throw std::runtime_error("Expected ',' or ']' in array");
        }
        return JsonValue{std::move(arr)};
    }

    JsonValue parseObject() {
        expect('{');
        JsonObject obj;
        skipWs();
        if (peek() == '}') {
            next();
            return JsonValue{std::move(obj)};
        }
        while (true) {
            skipWs();
            std::string key = parseString();
            skipWs();
            expect(':');
            obj.emplace(std::move(key), parseValue());
            skipWs();
            char c = next();
            if (c == '}') break;
            if (c != ',') throw std::runtime_error("Expected ',' or '}' in object");
        }
        return JsonValue{std::move(obj)};
    }
};

inline JsonValue parseJsonString(const std::string& text) {
    return JsonParser(text).parse();
}

}  // namespace sim
