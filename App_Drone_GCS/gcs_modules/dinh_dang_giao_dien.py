QSS_STYLESHEET = """
    QMainWindow { background-color: #1e1e1e; }
    QLabel { color: #ffffff; font-weight: bold; }
    QGroupBox { color: #00ffcc; font-weight: bold; border: 1px solid #444;
                margin-top: 15px; border-radius: 5px; }
    QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }
    QPushButton { background-color: #007acc; color: white; border-radius: 4px;
                  padding: 6px 12px; font-weight: bold; }
    QPushButton:hover { background-color: #0099ff; }
    QLineEdit, QComboBox { background-color: #333333; color: white;
                           border: 1px solid #555; padding: 5px; border-radius: 3px; }
    QTabWidget::pane { border: 1px solid #444; background: #252525; }
    QTabBar::tab { background: #333; color: #ccc; padding: 10px 25px;
                   margin-right: 2px; font-weight: bold;
                   border-top-left-radius: 4px; border-top-right-radius: 4px; }
    QTabBar::tab:selected { background: #007acc; color: white; }
    QCheckBox { color: white; font-weight: bold; font-size: 14px; }

    QMessageBox { background-color: #252525; }
    QMessageBox QLabel { color: #ffffff; font-size: 14px; font-weight: normal; }
    QMessageBox QPushButton { background-color: #007acc; color: white; min-width: 75px; }
"""
