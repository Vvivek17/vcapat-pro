@echo off
REM Build on Windows 10/11 from a Python 3.11 virtual environment.
python -m pip install -r requirements.txt pyinstaller
pyinstaller --noconfirm --clean --windowed --name VCAPAT_PRO --icon "assets/icon.ico" --add-data "assets;assets" --add-data "docs;docs" --add-data "scenarios;scenarios" --add-data "vcapat/web_ui.html;vcapat" main.py
