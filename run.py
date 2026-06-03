import os               # Files and folders
import platform         # Detect the platform
import subprocess       # Run external programs
import sys              # Access command line
import shutil           # Copy funcitonality


BUILD_DIR = "build"

def run(cmd):
    ret = subprocess.run(cmd)
    if ret.returncode != 0:
        sys.exit(ret.returncode)

def main():
    args = sys.argv[1:]     # Read command line 
    
    run(["cmake", "-S", ".", "-B", BUILD_DIR, "-DCMAKE_BUILD_TYPE=Release"]) # cmake -S . -B build -DCMAKE_BUILD_TYPE=Release 
    run(["cmake", "--build", BUILD_DIR, "--parallel"]) #Parallel - Compile using multiple CPU cores

    # UNIT TESTS via CTest
    print("----------GTEST-----------")
    run(["ctest", "--test-dir", BUILD_DIR, "--output-on-failure"]) # --test-dir build, looks for the tests in build directory, --output-on-failure shows GTest output in the console if a test fails
    print("----------GTEST-----------") 

    # exe after this block contains the exact location of the compiled program.
    if platform.system() == "Windows":
        suffix = ".exe"
    else:
        suffix = ""
    exe = os.path.abspath(os.path.join(BUILD_DIR, f"eae_firmware{suffix}")) #abspath converts to full path

    # copying executable to dist
    dist_dir = os.path.abspath("dist")
    os.makedirs(dist_dir, exist_ok=True)
    dist_exe = os.path.join(dist_dir, f"eae_firmware{suffix}")
    shutil.copy2(exe, dist_exe)

    run([exe] + args)       # Run code/executable with any user inputs

    

if __name__ == "__main__":
    main()