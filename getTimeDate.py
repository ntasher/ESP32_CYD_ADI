import datetime

# Generates YYMMDDHHMM format (e.g., 2603121816)
now = datetime.datetime.now()
timestamp = now.strftime("%y%m%d%H%M")

# This outputs the flag that PlatformIO will inject into the compiler
print(f"'-DBUILD_TIMESTAMP=\"{timestamp}\"'")