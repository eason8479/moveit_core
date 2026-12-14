#include <iostream>
#include <nlohmann/json.hpp>

using json = nlohmann::json;

int main() {
    // 1. 建立 JSON 物件
    json user = {
        {"name", "Alice"},
        {"age", 28},
        {"active", true},
        {"skills", {"C++", "Python"}}
    };

    // 2. 新增或修改欄位
    user["role"] = "Engineer";
    user["skills"].push_back("CMake");

    // 3. 讀取欄位（建議搭配 contains 或 at 避免缺鍵例外）
    if (user.contains("name")) {
        std::string name = user["name"].get<std::string>();
        int age = user.at("age").get<int>();
        std::cout << name << " (" << age << ")\n";
    }

    // 4. 序列化成 JSON 字串（傳入 2 代表縮排美化）
    std::cout << user.dump(4) << '\n';

    // 5. 反序列化（解析 JSON 字串）
    auto parsed = json::parse(R"({"status": "ok", "count": 3})");
    std::cout << parsed["count"] << '\n';
}
