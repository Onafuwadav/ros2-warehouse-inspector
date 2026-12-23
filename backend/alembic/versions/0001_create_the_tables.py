# Create the tables

import sqlalchemy as sa
from sqlalchemy.dialects import postgresql

from alembic import op

revision = '0001'
down_revision = None
branch_labels = None
depends_on = None


def upgrade() -> None:
    op.create_table(
        'robots',
        sa.Column('id', sa.Integer(), nullable=False),
        sa.Column('name', sa.String(length=64), nullable=False),
        sa.Column('key_hash', sa.String(length=64), nullable=False),
        sa.Column(
            'created_at',
            sa.DateTime(timezone=True),
            server_default=sa.text('now()'),
            nullable=False,
        ),
        sa.Column('last_seen_at', sa.DateTime(timezone=True), nullable=True),
        sa.PrimaryKeyConstraint('id', name=op.f('pk_robots')),
        sa.UniqueConstraint('key_hash', name=op.f('uq_robots_key_hash')),
        sa.UniqueConstraint('name', name=op.f('uq_robots_name')),
    )
    op.create_table(
        'users',
        sa.Column('id', sa.Integer(), nullable=False),
        sa.Column('email', sa.String(length=320), nullable=False),
        sa.Column('password_hash', sa.String(length=255), nullable=False),
        sa.Column(
            'created_at',
            sa.DateTime(timezone=True),
            server_default=sa.text('now()'),
            nullable=False,
        ),
        sa.PrimaryKeyConstraint('id', name=op.f('pk_users')),
        sa.UniqueConstraint('email', name=op.f('uq_users_email')),
    )
    op.create_table(
        'tasks',
        sa.Column('id', sa.Integer(), nullable=False),
        sa.Column('robot_id', sa.Integer(), nullable=False),
        sa.Column('created_by', sa.Integer(), nullable=True),
        sa.Column('kind', sa.String(length=16), nullable=False),
        sa.Column('params', postgresql.JSONB(astext_type=sa.Text()), nullable=False),
        sa.Column('status', sa.String(length=16), nullable=False),
        sa.Column('detail', sa.String(length=1000), nullable=False),
        sa.Column(
            'created_at',
            sa.DateTime(timezone=True),
            server_default=sa.text('now()'),
            nullable=False,
        ),
        sa.Column(
            'updated_at',
            sa.DateTime(timezone=True),
            server_default=sa.text('now()'),
            nullable=False,
        ),
        sa.ForeignKeyConstraint(
            ['created_by'],
            ['users.id'],
            name=op.f('fk_tasks_created_by_users'),
            ondelete='SET NULL',
        ),
        sa.ForeignKeyConstraint(
            ['robot_id'], ['robots.id'], name=op.f('fk_tasks_robot_id_robots'), ondelete='CASCADE'
        ),
        sa.PrimaryKeyConstraint('id', name=op.f('pk_tasks')),
    )
    op.create_index(
        op.f('ix_tasks_robot_id_status'), 'tasks', ['robot_id', 'status'], unique=False
    )
    op.create_table(
        'runs',
        sa.Column('id', sa.Uuid(), nullable=False),
        sa.Column('robot_id', sa.Integer(), nullable=False),
        sa.Column('task_id', sa.Integer(), nullable=True),
        sa.Column('kind', sa.String(length=16), nullable=False),
        sa.Column('status', sa.String(length=16), nullable=False),
        sa.Column('started_at', sa.DateTime(timezone=True), nullable=False),
        sa.Column('ended_at', sa.DateTime(timezone=True), nullable=True),
        sa.ForeignKeyConstraint(
            ['robot_id'], ['robots.id'], name=op.f('fk_runs_robot_id_robots'), ondelete='CASCADE'
        ),
        sa.ForeignKeyConstraint(
            ['task_id'], ['tasks.id'], name=op.f('fk_runs_task_id_tasks'), ondelete='SET NULL'
        ),
        sa.PrimaryKeyConstraint('id', name=op.f('pk_runs')),
    )
    op.create_index(
        op.f('ix_runs_robot_id_started_at'), 'runs', ['robot_id', 'started_at'], unique=False
    )
    op.create_table(
        'deliveries',
        sa.Column('run_id', sa.Uuid(), nullable=False),
        sa.Column('seq', sa.BigInteger(), autoincrement=False, nullable=False),
        sa.Column('stamp', sa.DateTime(timezone=True), nullable=False),
        sa.Column('colour', sa.String(length=64), nullable=False),
        sa.Column('source', sa.String(length=64), nullable=True),
        sa.Column('destination', sa.String(length=64), nullable=False),
        sa.Column('outcome', sa.String(length=16), nullable=False),
        sa.Column('message', sa.String(length=1000), nullable=False),
        sa.Column('pick_attempts', sa.Integer(), nullable=False),
        sa.Column('duration_s', sa.Double(), nullable=False),
        sa.ForeignKeyConstraint(
            ['run_id'], ['runs.id'], name=op.f('fk_deliveries_run_id_runs'), ondelete='CASCADE'
        ),
        sa.PrimaryKeyConstraint('run_id', 'seq', name=op.f('pk_deliveries')),
    )
    op.create_table(
        'events',
        sa.Column('run_id', sa.Uuid(), nullable=False),
        sa.Column('seq', sa.BigInteger(), autoincrement=False, nullable=False),
        sa.Column('stamp', sa.DateTime(timezone=True), nullable=False),
        sa.Column('level', sa.String(length=16), nullable=False),
        sa.Column('source', sa.String(length=64), nullable=False),
        sa.Column('code', sa.String(length=64), nullable=False),
        sa.Column('message', sa.String(length=1000), nullable=False),
        sa.ForeignKeyConstraint(
            ['run_id'], ['runs.id'], name=op.f('fk_events_run_id_runs'), ondelete='CASCADE'
        ),
        sa.PrimaryKeyConstraint('run_id', 'seq', name=op.f('pk_events')),
    )
    op.create_table(
        'inspections',
        sa.Column('run_id', sa.Uuid(), nullable=False),
        sa.Column('seq', sa.BigInteger(), autoincrement=False, nullable=False),
        sa.Column('stamp', sa.DateTime(timezone=True), nullable=False),
        sa.Column('shelf', sa.String(length=64), nullable=False),
        sa.Column('expected_marker', sa.Integer(), nullable=False),
        sa.Column('observed_marker', sa.Integer(), nullable=True),
        sa.Column('status', sa.String(length=16), nullable=False),
        sa.Column('focus_score', sa.Double(), nullable=False),
        sa.Column('marker_error_m', sa.Double(), nullable=True),
        sa.Column('dwell_s', sa.Double(), nullable=False),
        sa.ForeignKeyConstraint(
            ['run_id'], ['runs.id'], name=op.f('fk_inspections_run_id_runs'), ondelete='CASCADE'
        ),
        sa.PrimaryKeyConstraint('run_id', 'seq', name=op.f('pk_inspections')),
    )
    op.create_table(
        'poses',
        sa.Column('run_id', sa.Uuid(), nullable=False),
        sa.Column('seq', sa.BigInteger(), autoincrement=False, nullable=False),
        sa.Column('stamp', sa.DateTime(timezone=True), nullable=False),
        sa.Column('x', sa.Double(), nullable=False),
        sa.Column('y', sa.Double(), nullable=False),
        sa.Column('yaw', sa.Double(), nullable=False),
        sa.Column('linear', sa.Double(), nullable=False),
        sa.Column('angular', sa.Double(), nullable=False),
        sa.ForeignKeyConstraint(
            ['run_id'], ['runs.id'], name=op.f('fk_poses_run_id_runs'), ondelete='CASCADE'
        ),
        sa.PrimaryKeyConstraint('run_id', 'seq', name=op.f('pk_poses')),
    )


def downgrade() -> None:
    op.drop_table('poses')
    op.drop_table('inspections')
    op.drop_table('events')
    op.drop_table('deliveries')
    op.drop_index(op.f('ix_runs_robot_id_started_at'), table_name='runs')
    op.drop_table('runs')
    op.drop_index(op.f('ix_tasks_robot_id_status'), table_name='tasks')
    op.drop_table('tasks')
    op.drop_table('users')
    op.drop_table('robots')
