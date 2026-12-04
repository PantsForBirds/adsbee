// Minimal JSON value reader for the parity fixtures (numbers, strings, true/false/null, arrays, objects).
#pragma once
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

struct JVal {
    enum T { kNull, kBool, kNum, kStr, kArr, kObj } t = kNull;
    bool b = false;
    double n = NAN;
    std::string s;
    std::vector<JVal> a;
    std::map<std::string, JVal> o;
    bool IsNull() const { return t == kNull; }
    double Num() const { return t == kNum ? n : t == kBool ? (b ? 1 : 0) : NAN; }  // null -> NaN (the UI's null)
    const JVal& operator[](const char* k) const {
        static JVal nul;
        auto it = o.find(k);
        return it == o.end() ? nul : it->second;
    }
};

class JParser {
   public:
    explicit JParser(const char* p) : p_(p) {}
    JVal Parse() {
        Ws();
        JVal v;
        if (*p_ == '{') {
            v.t = JVal::kObj;
            p_++;
            Ws();
            if (*p_ == '}') { p_++; return v; }
            for (;;) {
                Ws();
                JVal k = Parse();
                Ws();
                if (*p_ == ':') p_++;
                v.o[k.s] = Parse();
                Ws();
                if (*p_ == ',') { p_++; continue; }
                if (*p_ == '}') p_++;
                break;
            }
        } else if (*p_ == '[') {
            v.t = JVal::kArr;
            p_++;
            Ws();
            if (*p_ == ']') { p_++; return v; }
            for (;;) {
                v.a.push_back(Parse());
                Ws();
                if (*p_ == ',') { p_++; continue; }
                if (*p_ == ']') p_++;
                break;
            }
        } else if (*p_ == '"') {
            v.t = JVal::kStr;
            p_++;
            while (*p_ && *p_ != '"') {
                if (*p_ == '\\') {
                    p_++;
                    char c = *p_++;
                    if (c == 'n') v.s += '\n';
                    else if (c == 't') v.s += '\t';
                    else if (c == 'u') { v.s += (char)strtol(std::string(p_, 4).c_str(), nullptr, 16); p_ += 4; }
                    else v.s += c;
                } else v.s += *p_++;
            }
            if (*p_ == '"') p_++;
        } else if (!strncmp(p_, "true", 4)) { v.t = JVal::kBool; v.b = true; p_ += 4; }
        else if (!strncmp(p_, "false", 5)) { v.t = JVal::kBool; v.b = false; p_ += 5; }
        else if (!strncmp(p_, "null", 4)) { v.t = JVal::kNull; p_ += 4; }
        else { char* e; v.t = JVal::kNum; v.n = strtod(p_, &e); p_ = e; }
        return v;
    }
    const char* rest() const { return p_; }
   private:
    void Ws() { while (*p_ == ' ' || *p_ == '\t' || *p_ == '\n' || *p_ == '\r') p_++; }
    const char* p_;
};
