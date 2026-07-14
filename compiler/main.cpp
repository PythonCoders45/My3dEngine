#include <iostream>
#include <fstream>
#include <string>
#include <regex>
#include <sstream>
#include <vector>

// Helper to clean up whitespace around tokens
std::string trim(const std::string& str) {
    size_t first = str.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return "";
    size_t last = str.find_last_not_of(" \t\r\n");
    return str.substr(first, (last - first + 1));
}

// Helper function to split string parameters
std::vector<std::string> split(const std::string& s, char delimiter) {
    std::vector<std::string> tokens;
    std::string token;
    std::istringstream tokenStream(s);
    while (std::getline(tokenStream, token, delimiter)) {
        std::string trimmed = trim(token);
        if (!trimmed.empty()) {
            tokens.push_back(trimmed);
        }
    }
    return tokens;
}

std::string transpileLJS(const std::string& ljsCode) {
    std::string result = ljsCode;

    // 1. Strip Squirrel-style single-line comments that use '#' (convert to '//')
    result = std::regex_replace(result, std::regex(R"(#([^\n]*))"), "//$1");

    // 2. Translate Squirrel 'local' keyword to C++ 'auto'
    // e.g., local x = 10; -> auto x = 10;
    result = std::regex_replace(result, std::regex(R"(\blocal\s+)"), "auto ");

    // 3. Translate typed variables: /*int*/ var x = 5; -> int x = 5;
    // Also supports 'local': /*float*/ local y = 1.2; -> float y = 1.2;
    std::regex typedVarRegex(R"(/\*([\w:<>\s,]+)\*/\s*(?:var|auto)\s+(\w+)\s*=\s*([^;]+);)");
    result = std::regex_replace(result, typedVarRegex, "$1 $2 = $3;");

    // 4. Translate untyped 'var' to C++ 'auto'
    std::regex untypedVarRegex(R"(\bvar\s+(\w+)\s*=\s*([^;]+);)");
    result = std::regex_replace(result, untypedVarRegex, "auto $1 = $2;");

    // 5. Translate Squirrel Arrays [1, 2, 3] with type hints: /*std::vector<int>*/ var arr = [1, 2, 3];
    // In C++, we swap square brackets to curly braces for initializer lists
    // This matches [...] when preceded by an assignment
    std::regex arrayInitRegex(R"(=\s*\[([^\]]*)\])");
    result = std::regex_replace(result, arrayInitRegex, "= {$1}");

    // 6. Class inheritance: class Child extends Parent -> class Child : public Parent
    std::regex classInheritRegex(R"(class\s+(\w+)\s+extends\s+(\w+)\s*\{)");
    result = std::regex_replace(result, classInheritRegex, "class $1 : public $2 {\npublic:");

    // 7. Base classes without inheritance: class Player { -> class Player { public:
    std::regex classBaseRegex(R"(class\s+(\w+)\s*(?!extends)\{)");
    result = std::regex_replace(result, classBaseRegex, "class $1 {\npublic:");

    // 8. Constructors: constructor(arg) -> ClassName(arg)
    // We search iteratively to find the class name and replace 'constructor' inside its scope
    std::regex classFinder(R"(class\s+(\w+))");
    std::smatch classMatch;
    std::string tempCode = result;
    while (std::regex_search(tempCode, classMatch, classFinder)) {
        std::string className = classMatch[1].str();
        // Match constructor inside this specific class block
        std::regex constructorRegex(R"(\bconstructor\s*\()");
        result = std::regex_replace(result, constructorRegex, className + "(");
        tempCode = classMatch.suffix().str();
    }

    // 9. Foreach loops: foreach(index, value in array) -> for(auto const& [index, value] : array)
    // Handles Squirrel's dictionary/table and array loop iterations
    std::regex foreachTwoParamRegex(R"(foreach\s*\(\s*(\w+)\s*,\s*(\w+)\s+in\s+([^)]+)\))");
    result = std::regex_replace(result, foreachTwoParamRegex, "for (auto const& [$1, $2] : $3)");

    // Single parameter foreach: foreach(value in array) -> for(auto const& value : array)
    std::regex foreachOneParamRegex(R"(foreach\s*\(\s*(\w+)\s+in\s+([^)]+)\))");
    result = std::regex_replace(result, foreachOneParamRegex, "for (auto const& $1 : $2)");

    // 10. Functions & Methods: function name(/*type*/ a, b) -> void/auto name(type a, auto b)
    std::regex funcRegex(R"(function\s+(\w+)\s*\(([^)]*)\))");
    std::smatch match;
    std::string funcTemp = result;
    while (std::regex_search(funcTemp, match, funcRegex)) {
        std::string funcName = match[1];
        std::string paramsRaw = match[2];
        std::string cppParams = "";

        if (!paramsRaw.empty()) {
            std::vector<std::string> params = split(paramsRaw, ',');
            for (size_t i = 0; i < params.size(); ++i) {
                std::string p = params[i];
                std::smatch paramCommentMatch;
                std::regex paramCommentRegex(R"(/\*([\w:<>\s,]+)\*/\s*(\w+))");
                
                if (std::regex_match(p, paramCommentMatch, paramCommentRegex)) {
                    cppParams += paramCommentMatch[1].str() + " " + paramCommentMatch[2].str();
                } else {
                    cppParams += "auto " + p;
                }
                if (i < params.size() - 1) cppParams += ", ";
            }
        }

        // We use 'auto' as a return type so C++14/17 compilers automatically deduce return types of functions
        std::string cppFuncSignature = "auto " + funcName + "(" + cppParams + ")";
        result = std::regex_replace(result, std::regex(R"(function\s+)" + funcName + R"(\s*\([^)]*\))"), cppFuncSignature);
        funcTemp = match.suffix().str();
    }

    // 11. Translate print statements: print("Text " + var) -> std::cout << "Text " << var << std::endl;
    std::regex printRegex(R"(print\(([^)]+)\);)");
    std::smatch printMatch;
    while (std::regex_search(result, printMatch, printRegex)) {
        std::string inner = printMatch[1];
        std::string formattedInner = std::regex_replace(inner, std::regex(R"(\s*\+\s*)"), " << ");
        std::string cppPrint = "std::cout << " + formattedInner + " << std::endl;";
        result = std::regex_replace(result, printRegex, cppPrint, std::regex_constants::format_first_only);
    }

    // 12. Format Output with headers
    std::string finalOutput = 
        "#pragma once\n"
        "#include <iostream>\n"
        "#include <string>\n"
        "#include <vector>\n"
        "#include <unordered_map>\n\n"
        "namespace LJSGenerated {\n\n" + 
        result + 
        "\n\n}";

    return finalOutput;
}

int main(int argc, char* argv[]) {
    if (argc < 2) {
        std::cout << "Usage: ljs_compiler <input_file.ljs>" << std::endl;
        return 1;
    }

    std::string inputFilePath = argv[1];
    std::ifstream inputFile(inputFilePath);
    if (!inputFile.is_open()) {
        std::cerr << "Error: Could not open file " << inputFilePath << std::endl;
        return 1;
    }

    std::stringstream buffer;
    buffer << inputFile.rdbuf();
    std::string ljsCode = buffer.str();
    inputFile.close();

    std::string cppCode = transpileLJS(ljsCode);

    std::string outputFilePath = std::regex_replace(inputFilePath, std::regex("\\.ljs$"), ".h");
    if (outputFilePath == inputFilePath) {
        outputFilePath += ".h";
    }

    std::ofstream outputFile(outputFilePath);
    if (!outputFile.is_open()) {
        std::cerr << "Error: Could not write file " << outputFilePath << std::endl;
        return 1;
    }

    outputFile << cppCode;
    outputFile.close();

    std::cout << "Transpiled Squirrel-to-C++ Successfully: " << outputFilePath << std::endl;
    return 0;
}
