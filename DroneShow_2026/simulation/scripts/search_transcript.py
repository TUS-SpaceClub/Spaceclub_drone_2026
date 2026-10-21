import json

transcript_path = '/mnt/c/Users/ymori/.gemini/antigravity/brain/cb9f6b3c-14c9-4194-9f65-e7ba93a3d09b/.system_generated/logs/transcript.jsonl'
with open(transcript_path, 'r', encoding='utf-8') as f:
    for i, line in enumerate(f):
        if 2400 <= i <= 2515:
            obj = json.loads(line)
            calls = obj.get("tool_calls")
            if calls:
                for c in calls:
                    arg_str = str(c.get('args', ''))
                    if 'param' in arg_str or 'ntm_flight' in arg_str or 'write_to_file' in c.get('name', ''):
                        print(f"Step {i}: {c.get('name')} {arg_str[:120]}")
