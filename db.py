import psycopg2

# Connect to DB
conn = psycopg2.connect(
    dbname="robot_sim",
    user="postgres",
    password="2622",
    host="localhost",
    port="5432"
)

cur = conn.cursor()

# Create table
cur.execute("""
CREATE TABLE IF NOT EXISTS test(
    id SERIAL PRIMARY KEY,
    name TEXT
)
""")

# Insert data
cur.execute("INSERT INTO test (name) VALUES (%s)", ("Robot1",))

conn.commit()

print("Data inserted!")

cur.close()
conn.close()
