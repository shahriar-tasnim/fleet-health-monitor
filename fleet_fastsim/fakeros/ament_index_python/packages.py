import os


def get_package_share_directory(package):
    return {"fleet_sim": os.environ["FLEET_SIM_SHARE"]}[package]
