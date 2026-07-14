#include <iostream>
#include <fstream>
#include <string>
#include <vector>
#include <filesystem>
#include <regex>
#include <sstream>
#include <iomanip>
#include "miniz.h"

namespace fs = std::filesystem;

// ============================================================================
// LJS TRANSPILER SUB-SYSTEM
// ============================================================================
std::string trim(const std::string& str) {
    size_t first = str.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return "";
    size_t last = str.find_last_not_of(" \t\r\n");
    return str.substr(first, (last - first + 1));
}

std::vector<std::string> split(const std::string& s, char delimiter) {
    std::vector<std::string> tokens;
    std::string token;
    std::istringstream tokenStream(s);
    while (std::getline(tokenStream, token, delimiter)) {
        std::string trimmed = trim(token);
        if (!trimmed.empty()) tokens.push_back(trimmed);
    }
    return tokens;
}

std::string transpileLJS(const std::string& ljsCode) {
    std::string result = ljsCode;
    result = std::regex_replace(result, std::regex(R"(#([^\n]*))"), "//$1");
    result = std::regex_replace(result, std::regex(R"(\blocal\s+)"), "auto ");
    result = std::regex_replace(result, std::regex(R"(/\*([\w:<>\s,]+)\*/\s*(?:var|auto)\s+(\w+)\s*=\s*([^;]+);)"), "$1 $2 = $3;");
    result = std::regex_replace(result, std::regex(R"(\bvar\s+(\w+)\s*=\s*([^;]+);)"), "auto $1 = $2;");
    result = std::regex_replace(result, std::regex(R"(=\s*\[([^\]]*)\])"), "= {$1}");
    result = std::regex_replace(result, std::regex(R"(class\s+(\w+)\s+extends\s+(\w+)\s*\{)"), "class $1 : public $2 {\npublic:");
    result = std::regex_replace(result, std::regex(R"(class\s+(\w+)\s*(?!extends)\{)"), "class $1 {\npublic:");

    std::regex classFinder(R"(class\s+(\w+))");
    std::smatch classMatch;
    std::string tempCode = result;
    while (std::regex_search(tempCode, classMatch, classFinder)) {
        std::string className = classMatch[1].str();
        std::regex constructorRegex(R"(\bconstructor\s*\()");
        result = std::regex_replace(result, constructorRegex, className + "(");
        tempCode = classMatch.suffix().str();
    }

    result = std::regex_replace(result, std::regex(R"(foreach\s*\(\s*(\w+)\s*,\s*(\w+)\s+in\s+([^)]+)\))"), "for (auto const& [$1, $2] : $3)");
    result = std::regex_replace(result, std::regex(R"(foreach\s*\(\s*(\w+)\s+in\s+([^)]+)\))"), "for (auto const& $1 : $2)");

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
                if (std::regex_match(p, paramCommentMatch, std::regex(R"(/\\*([\w:<>\s,]+)\*/\s*(\w+))"))) {
                    cppParams += paramCommentMatch[1].str() + " " + paramCommentMatch[2].str();
                } else {
                    cppParams += "auto " + p;
                }
                if (i < params.size() - 1) cppParams += ", ";
            }
        }
        std::string cppFuncSignature = "auto " + funcName + "(" + cppParams + ")";
        result = std::regex_replace(result, std::regex(R"(function\s+)" + funcName + R"(\s*\([^)]*\))"), cppFuncSignature);
        funcTemp = match.suffix().str();
    }

    std::regex printRegex(R"(print\(([^)]+)\);)");
    std::smatch printMatch;
    while (std::regex_search(result, printMatch, printRegex)) {
        std::string inner = printMatch[1];
        std::string formattedInner = std::regex_replace(inner, std::regex(R"(\s*\+\s*)"), " << ");
        std::string cppPrint = "std::cout << " + formattedInner + " << std::endl;";
        result = std::regex_replace(result, printRegex, cppPrint, std::regex_constants::format_first_only);
    }

    return "#pragma once\n#include <iostream>\n#include <string>\n#include <vector>\n#include <unordered_map>\n\nnamespace LJSGenerated {\n\n" + result + "\n\n}";
}

// Helper to determine spatial and descriptive metadata properties for the manifest
void getMetadata(const fs::path& path, const std::string& category, float& outX, float& outY, float& outZ, std::string& outProps) {
    // Default positions
    outX = 0.0f;
    outY = 0.0f;
    outZ = 0.0f;

    if (category == "SCRIPT_SOURCE") {
        outProps = "compiled=true;language=LJS;priority=1";
    } else if (category == "TEXTURE_ASSET") {
        outProps = "format=PNG;wrapMode=Clamp;mipmaps=true";
    } else if (category == "AUDIO_ASSET") {
        outProps = "volume=1.0;looped=false;spatial3D=true";
    } else if (category == "PHYSICAL_PART" || category == "3D_MODEL") {
        // Example: Mock 3D coordinates where this part is placed in the workspace
        outX = 0.0f;
        outY = 10.0f; // Default spawning height
        outZ = 0.0f;
        outProps = "anchored=false;mass=5.0;material=Plastic";
    } else {
        outProps = "type=generic";
    }
}

// ============================================================================
// MAIN PIPELINE PROCESSOR
// ============================================================================
int main(int argc, char* argv[]) {
    if (argc < 3) {
        std::cout << "Usage: implicit_scrambler <project_directory> <output_name>\n";
        return 1;
    }

    fs::path projectDir(argv[1]);
    std::string outputGameName = argv[2];
    std::string zipFileName = outputGameName + ".game";

    if (!fs::exists(projectDir) || !fs::is_directory(projectDir)) {
        std::cerr << "Error: Project directory does not exist!\n";
        return 1;
    }

    // 1. Compile LJS to C++ Headers
    std::cout << "[Step 1] Compiling scripting files (.ljs) to headers...\n";
    for (const auto& entry : fs::recursive_directory_iterator(projectDir)) {
        if (entry.path().extension() == ".ljs") {
            std::cout << " -> Transpiling: " << entry.path().filename().string() << "\n";
            
            std::ifstream inFile(entry.path());
            std::stringstream buffer;
            buffer << inFile.rdbuf();
            inFile.close();

            std::string compiledCode = transpileLJS(buffer.str());

            fs::path outHeaderPath = entry.path();
            outHeaderPath.replace_extension(".h");
            std::ofstream outFile(outHeaderPath);
            outFile << compiledCode;
            outFile.close();
        }
    }

    // 2. Discover, rename files dynamically, and generate manifest.txt data
    std::cout << "\n[Step 2] Building file map & generating property data...\n";
    std::stringstream manifestStream;
    manifestStream << "StoredName | OriginalPath | Category | X | Y | Z | Properties\n";

    struct PackedFile {
        fs::path diskPath;
        std::string scrambledName;
    };

    std::vector<PackedFile> filesToPack;
    int fileCounter = 1;

    for (const auto& entry : fs::recursive_directory_iterator(projectDir)) {
        if (fs::is_regular_file(entry.path())) {
            std::string ext = entry.path().extension().string();
            
            // Generate sequential obfuscated name inside the ZIP
            std::string scrambledName = std::to_string(fileCounter++) + ".lji";

            fs::path relativePath = fs::relative(entry.path(), projectDir);
            std::string category = "GENERIC_ASSET";

            if (ext == ".ljs") category = "SCRIPT_SOURCE";
            else if (ext == ".h" || ext == ".hpp") category = "CPP_HEADER";
            else if (ext == ".cpp") category = "CPP_SOURCE";
            else if (ext == ".png" || ext == ".jpg" || ext == ".tga") category = "TEXTURE_ASSET";
            else if (ext == ".wav" || ext == ".mp3") category = "AUDIO_ASSET";
            else if (ext == ".obj" || ext == ".fbx") category = "3D_MODEL";

            // Extract coordinates and properties
            float x, y, z;
            std::string properties;
            getMetadata(entry.path(), category, x, y, z, properties);

            // Append to manifest dataset
            manifestStream << scrambledName << " | " 
                           << relativePath.generic_string() << " | " 
                           << category << " | "
                           << std::fixed << std::setprecision(2) << x << " | " 
                           << y << " | " 
                           << z << " | " 
                           << properties << "\n";

            filesToPack.push_back({entry.path(), scrambledName});
        }
    }

    // Write temp manifest
    fs::path tempManifestPath = projectDir / "manifest.txt";
    std::ofstream manifestFile(tempManifestPath);
    manifestFile << manifestStream.str();
    manifestFile.close();

    // 3. Compress into .game archive
    std::cout << "\n[Step 3] Compiling assets into '" << zipFileName << "'...\n";
    
    mz_zip_archive zipArchive;
    memset(&zipArchive, 0, sizeof(zipArchive));

    if (!mz_zip_writer_init_file(&zipArchive, zipFileName.c_str(), 0)) {
        std::cerr << "Error: Could not initialize zip file!\n";
        fs::remove(tempManifestPath);
        return 1;
    }

    // Pack the manifest first
    std::cout << " -> Packing database: manifest.txt\n";
    if (!mz_zip_writer_add_file(&zipArchive, "manifest.txt", tempManifestPath.string().c_str(), nullptr, 0, MZ_DEFAULT_COMPRESSION)) {
        std::cerr << "Error failed to write manifest to archive!\n";
    }

    // Pack the rest under their renamed .lji identities
    for (const auto& file : filesToPack) {
        std::cout << " -> Packing: " << file.diskPath.filename().string() << " as -> " << file.scrambledName << "\n";

        if (!mz_zip_writer_add_file(&zipArchive, file.scrambledName.c_str(), file.diskPath.string().c_str(), nullptr, 0, MZ_DEFAULT_COMPRESSION)) {
            std::cerr << "Error: Failed to archive " << file.diskPath.string() << "\n";
            mz_zip_writer_end(&zipArchive);
            fs::remove(tempManifestPath);
            return 1;
        }
    }

    if (!mz_zip_writer_finalize_archive(&zipArchive)) {
        std::cerr << "Error: Failed to finalize archive.\n";
        mz_zip_writer_end(&zipArchive);
        fs::remove(tempManifestPath);
        return 1;
    }

    mz_zip_writer_end(&zipArchive);
    fs::remove(tempManifestPath); // Clean developer workspace

    std::cout << "\nBuild Complete! Packed " << filesToPack.size() + 1 
              << " files into '" << zipFileName << "' successfully.\n";

    return 0;
}
