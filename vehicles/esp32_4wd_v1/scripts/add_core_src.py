Import("env")
import os

core_src = os.path.abspath(os.path.join(env["PROJECT_DIR"], "..", "..", "core", "src"))
env.BuildSources(os.path.join("$BUILD_DIR", "core_src"), core_src)
