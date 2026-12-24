# Add recordings

import sqlalchemy as sa
from sqlalchemy.dialects import postgresql

from alembic import op

revision = '0003'
down_revision = '0002'
branch_labels = None
depends_on = None


def upgrade() -> None:
    op.create_table(
        'recordings',
        sa.Column('run_id', sa.Uuid(), nullable=False),
        sa.Column('started_at', sa.DateTime(timezone=True), nullable=False),
        sa.Column('length_s', sa.Double(), nullable=False),
        sa.Column('is_cut_off', sa.Boolean(), nullable=False),
        sa.ForeignKeyConstraint(
            ['run_id'], ['runs.id'], name=op.f('fk_recordings_run_id_runs'), ondelete='CASCADE'
        ),
        sa.PrimaryKeyConstraint('run_id', name=op.f('pk_recordings')),
    )
    op.create_table(
        'incidents',
        sa.Column('run_id', sa.Uuid(), nullable=False),
        sa.Column('number', sa.Integer(), autoincrement=False, nullable=False),
        sa.Column('kind', sa.String(length=16), nullable=False),
        sa.Column('started_at', sa.DateTime(timezone=True), nullable=False),
        sa.Column('ended_at', sa.DateTime(timezone=True), nullable=False),
        sa.Column('x', sa.Double(), nullable=True),
        sa.Column('y', sa.Double(), nullable=True),
        sa.Column('shelf', sa.String(length=64), nullable=True),
        sa.Column('detail', sa.String(length=1000), nullable=False),
        sa.ForeignKeyConstraint(
            ['run_id'],
            ['recordings.run_id'],
            name=op.f('fk_incidents_run_id_recordings'),
            ondelete='CASCADE',
        ),
        sa.PrimaryKeyConstraint('run_id', 'number', name=op.f('pk_incidents')),
    )
    op.create_index(op.f('ix_incidents_started_at'), 'incidents', ['started_at'], unique=False)
    op.create_table(
        'pictures',
        sa.Column('run_id', sa.Uuid(), nullable=False),
        sa.Column('camera', sa.String(length=64), nullable=False),
        sa.Column('number', sa.Integer(), autoincrement=False, nullable=False),
        sa.Column('stamp_s', sa.Double(), nullable=False),
        sa.Column('jpeg', sa.LargeBinary(), nullable=False),
        sa.ForeignKeyConstraint(
            ['run_id'],
            ['recordings.run_id'],
            name=op.f('fk_pictures_run_id_recordings'),
            ondelete='CASCADE',
        ),
        sa.PrimaryKeyConstraint('run_id', 'camera', 'number', name=op.f('pk_pictures')),
    )
    op.create_table(
        'signals',
        sa.Column('run_id', sa.Uuid(), nullable=False),
        sa.Column('name', sa.String(length=64), nullable=False),
        sa.Column('stamps', postgresql.ARRAY(sa.Float()), nullable=False),
        sa.Column('values', postgresql.ARRAY(sa.Float()), nullable=False),
        sa.ForeignKeyConstraint(
            ['run_id'],
            ['recordings.run_id'],
            name=op.f('fk_signals_run_id_recordings'),
            ondelete='CASCADE',
        ),
        sa.PrimaryKeyConstraint('run_id', 'name', name=op.f('pk_signals')),
    )


def downgrade() -> None:
    op.drop_table('signals')
    op.drop_table('pictures')
    op.drop_index(op.f('ix_incidents_started_at'), table_name='incidents')
    op.drop_table('incidents')
    op.drop_table('recordings')
