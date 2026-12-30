# Apply the IUH local-search update

Target repository: `/home/khoaiuh/zackon_build_up`

1. Back up the current files:

```bash
cd /home/khoaiuh/zackon_build_up
cp robot_ui/chat_panel_widget.py robot_ui/chat_panel_widget.py.bak
```

2. Copy these bundle files into the repository, preserving paths:

- `robot_ui/chat_panel_widget.py`
- `robot_ui/iuh_local_search.py` (new)
- `tests/test_iuh_local_search.py` (new)

Do **not** replace `robot_ui/iuh_database.json`. It remains your repository-managed IUH data source.

3. Run the narrow regression suite:

```bash
cd /home/khoaiuh/zackon_build_up
python3 -m unittest -v tests/test_iuh_local_search.py
```

4. Start the UI normally. No changes are required in `config.py` or `start_beson.sh`.

5. Manual acceptance checks:

- Ask: `Email phòng đào tạo là gì?` -> local JSON, no web.
- Ask: `IUH có bao nhiêu sinh viên?` -> local is insufficient, web fallback.
- Ask: `Địa chỉ là gì?` -> clarification, no guess.
- Ask: `Tin mới nhất của IUH là gì?` -> web route.
- Edit and save `robot_ui/iuh_database.json` while the UI is running, then ask the affected fact again -> the local retriever reloads the saved JSON on the next search.
