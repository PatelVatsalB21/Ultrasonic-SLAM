Import("env")
import os

host_sim_dir = os.path.abspath(
    os.path.join(env["PROJECT_DIR"], "..", "..", "environments", "host_sim")
)
env.BuildSources(
    os.path.join("$BUILD_DIR", "host_sim_src"),
    host_sim_dir,
    src_filter="+<host_main.cpp>",
)
